"""M9 Nav2 command adapter (SIMULATION scope): Nav2's continuous (v, w) commands -> the M5.5
locomotion node's discrete /cmd_vel commands.

Pure Python (no ROS graph); the node is m7_rclpy.CmdAdapterNode.

The locomotion node (m55_command.CommandMapper, opt-in --turning) accepts EITHER linear.x (walk
forward or backward at a stride level) OR angular.z (turn in place at a turning level), never
both; it maps a request to the fastest level not above it, and anything below the slowest level
to "stop". Nav2's controllers produce both at once and at any speed. The adapter decides, per
Nav2 command:

* turn  if |w| >= min_turn_rad_s and (|v| < min_walk_m_s or |w| / |v| > max_walk_curvature):
        angular.z = sign(w) * clamp(|w|, slowest, fastest turning rate)
* walk  elif |v| >= min_walk_m_s: linear.x = sign(v) * clamp(|v|, slowest, fastest walking speed)
        (w is dropped: the robot cannot turn while it walks; heading is corrected by turning)
* stop  otherwise (zero twist).

With steering (the adapter given the node's arcs; opt-in --turning --steering) the node can also
walk along a few fixed curves, left and right. A Nav2 command that would be walked (second rule)
then goes to the arc or the straight walk whose curvature is closest to w / |v|:

* arc   linear.x = sign(v) * the arc's speed, angular.z = sign(w) * the arc's yaw rate

at the arc's own speed, whatever Nav2 asked for. Curvatures between the tightest arc's and
max_walk_curvature are walked on the tightest arc. Without arcs nothing changes.

Clamping UP to the slowest level makes the robot move when Nav2 asks for any motion above the
thresholds, at a speed Nav2 did not request; Nav2's progress and goal checkers see the result.
A Nav2 command older than timeout_s is treated as stop. The adapter publishes at a fixed rate
(below the locomotion node's command-rate limits), so the locomotion lease stays fresh while
Nav2 runs, including explicit stops.

Non-claims: no path tracking of its own, no claim that Nav2 reaches any goal; that is what a run's
evidence measures.
"""

import math

SCHEMA = 'spiderx.m7.cmd_adapter/1'
WALK, TURN, STOP, ARC = 'walk', 'turn', 'stop', 'arc'


class AdapterError(ValueError):
    pass


def _finite(v):
    return isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v)


def _levels(name, values):
    vals = list(values)
    if not vals or not all(_finite(v) and v > 0 for v in vals) or \
            any(b <= a for a, b in zip(vals, vals[1:])):
        raise AdapterError(f'{name} must be increasing positive numbers')
    return tuple(float(v) for v in vals)


class CmdAdapter:
    def __init__(self, walk_levels_m_s, turn_levels_rad_s, min_walk_m_s=None,
                 min_turn_rad_s=None, max_walk_curvature=4.0, timeout_s=1.0, arcs=None):
        self.walk = _levels('walk_levels_m_s', walk_levels_m_s)
        self.turn = _levels('turn_levels_rad_s', turn_levels_rad_s)
        # default thresholds: a quarter of the slowest level
        self.min_walk = self.walk[0] / 4 if min_walk_m_s is None else float(min_walk_m_s)
        self.min_turn = self.turn[0] / 4 if min_turn_rad_s is None else float(min_turn_rad_s)
        for name, v in (('min_walk_m_s', self.min_walk), ('min_turn_rad_s', self.min_turn),
                        ('max_walk_curvature', max_walk_curvature), ('timeout_s', timeout_s)):
            if not (_finite(v) and v > 0):
                raise AdapterError(f'{name} must be a positive number')
        self.max_curvature = float(max_walk_curvature)
        self.timeout_s = float(timeout_s)
        # opt-in: the locomotion node's forward arcs, (speed m/s, signed yaw rate rad/s)
        self.arcs = None
        if arcs is not None:
            arcs = [tuple(a) for a in arcs]
            if not arcs or not all(len(a) == 2 and _finite(a[0]) and _finite(a[1]) and
                                   a[0] > 0 and a[1] != 0 for a in arcs):
                raise AdapterError('arcs must be (speed > 0, yaw rate != 0) pairs')
            self.arcs = tuple((float(v), float(w)) for v, w in arcs)
        self.last = None                    # (receipt time, v, w)
        self.counts = {WALK: 0, TURN: 0, STOP: 0, 'stale': 0, 'nonfinite': 0,
                       'angular_dropped': 0, 'raised_to_slowest': 0}
        if self.arcs is not None:
            self.counts[ARC] = 0

    def on_nav(self, now, v, w):
        """A Nav2 command (linear.x, angular.z) received at `now` (s, monotonic)."""
        if not (_finite(v) and _finite(w)):
            self.counts['nonfinite'] += 1
            self.last = None
            return
        self.last = (now, float(v), float(w))

    def decide(self, v, w):
        """(kind, linear_x, angular_z) for one Nav2 command."""
        av, aw = abs(v), abs(w)
        if aw >= self.min_turn and (av < self.min_walk or aw / av > self.max_curvature):
            rate = min(max(aw, self.turn[0]), self.turn[-1])
            return TURN, 0.0, math.copysign(rate, w)
        if av >= self.min_walk:
            arc = self._arc(v, w)
            if arc is not None:
                return ARC, math.copysign(arc[0], v), math.copysign(arc[1], w)
            speed = min(max(av, self.walk[0]), self.walk[-1])
            return WALK, math.copysign(speed, v), 0.0
        return STOP, 0.0, 0.0

    def _arc(self, v, w):
        """The arc closest in curvature to the command, or None when walking straight is closer
        (or without arcs). Backwards follows the same arc in reverse: both signs flip."""
        if self.arcs is None:
            return None
        k = w / v
        best = min(self.arcs, key=lambda a: abs(a[1] / a[0] - k))
        return best if abs(best[1] / best[0] - k) < abs(k) else None

    def output(self, now):
        """The (linear_x, angular_z) to publish now, and its kind; counts every output."""
        if self.last is None or now - self.last[0] > self.timeout_s:
            if self.last is not None:
                self.counts['stale'] += 1
            self.counts[STOP] += 1
            return STOP, 0.0, 0.0
        _, v, w = self.last
        kind, lx, az = self.decide(v, w)
        self.counts[kind] += 1
        if kind == WALK and w != 0.0:
            self.counts['angular_dropped'] += 1
        if (kind == WALK and abs(v) < self.walk[0]) or (kind == TURN and abs(w) < self.turn[0]):
            self.counts['raised_to_slowest'] += 1
        return kind, lx, az

    def describe(self):
        out = {'schema': SCHEMA, 'walk_levels_m_s': list(self.walk),
               'turn_levels_rad_s': list(self.turn), 'min_walk_m_s': self.min_walk,
               'min_turn_rad_s': self.min_turn, 'max_walk_curvature': self.max_curvature,
               'timeout_s': self.timeout_s}
        if self.arcs is not None:
            out['arcs'] = [list(a) for a in self.arcs]
        return out


__all__ = ['CmdAdapter', 'AdapterError', 'WALK', 'TURN', 'STOP', 'ARC', 'SCHEMA']
