"""M5.5 operator intent: velocity-command validation, frame mapping and the renewable lease.

Pure Python (times are injected; no ROS graph).

Command convention (REP-103, the repository's /cmd_vel architecture, geometry_msgs/Twist):
    linear.x  forward  (m/s, + = robot front)
    linear.y  left     (m/s)
    angular.z yaw rate (rad/s, + = counter-clockwise seen from above)
SpiderX body frame (base_link, NOT REP-103): +x = robot RIGHT, +y = robot FRONT, +z = up
(verified: lidar_link has yaw +90 deg in base_link and its +x is the robot front). Hence
    v_base = R(+90 deg) . v_rep:   forward (1, 0) -> base +y,   left (0, 1) -> base -x,
and a yaw rate is the same number in both frames (both right-handed about +z).

Supported by the current gait (m55_crawl): forward and reverse along base +y only, at the discrete
validated speed levels. Lateral (linear.y) and turning (angular.z) are REJECTED explicitly, never
silently executed as something else. A requested speed maps to the fastest validated level that
does not exceed it (never faster than asked); below the deadband, or below the slowest level, it
means "stop".

In-place turning (opt-in: a CommandMapper given yaw_rates_rad_s, i.e. the locomotion node started
with --turning): a PURE yaw command (|linear.x| <= unsupported_tol) maps the same way to the
validated turning levels (family TURN; direction +1 = counter-clockwise, angular.z > 0). A
command with both linear.x and angular.z is REJECTED (command_combined_unsupported): the gait
cannot walk and turn at once, and the node never picks one for the caller. Without
yaw_rates_rad_s the mapping is exactly the one above.

Walking along a curve (opt-in on top of turning: a CommandMapper given arcs, i.e. the node started
with --turning --steering): a command with both linear.x and angular.z maps to a validated arc
(family ARC) that bends the same way (the sign of angular.z / linear.x; backwards follows the same
arc in reverse). Never faster than asked in EITHER component: only arcs whose speed is <=
|linear.x| and whose yaw rate is <= |angular.z| qualify, and the one that turns most is taken. If
none qualifies the command is valid and means "stop". Without arcs it stays rejected as above.

Lease (operator intent must be renewed): a valid command renews the lease at its RECEIPT time
(monotonic; Twist has no stamp). If no valid command arrives for lease_s the intent is
'lease_expired' and the session must stop - the last non-zero command is never kept alive.
Invalid commands (non-finite, unsupported components, too fast a rate) do not renew the lease.
"""

from dataclasses import dataclass
import collections
import math

FORWARD, REVERSE, STOPPED = 1, -1, 0
WALK, TURN, ARC = 'walk', 'turn', 'arc'   # gait families (TURN: yaw_rates_rad_s, ARC: arcs)

# rejection codes (each counted separately)
NONFINITE = 'command_nonfinite'
UNSUPPORTED_LATERAL = 'command_unsupported_lateral'
UNSUPPORTED_YAW = 'command_unsupported_yaw'
UNSUPPORTED_OTHER = 'command_unsupported_axis'
COMBINED = 'command_combined_unsupported'
RATE_EXCEEDED = 'command_rate_exceeded'


def rep103_to_base(vx, vy):
    """REP-103 (forward, left) -> base_link (x right, y front)."""
    return (-vy, vx)


def base_to_rep103(bx, by):
    return (by, -bx)


@dataclass(frozen=True)
class Intent:
    """The validated operator request: direction and speed level index (or stop)."""
    direction: int                 # FORWARD, REVERSE or STOPPED (TURN: +1 CCW, -1 CW)
    level: int = None              # index into the family's validated levels (None: stopped)
    requested_m_s: float = 0.0     # |forward speed| asked for (TURN: |yaw rate|, rad/s)
    granted_m_s: float = 0.0       # speed of the chosen level (TURN: rad/s)
    family: str = WALK             # WALK, TURN (yaw_rates_rad_s) or ARC (arcs)

    @property
    def moving(self):
        return self.direction != STOPPED


STOP = Intent(STOPPED)


class CommandMapper:
    """Maps one Twist-like command to an Intent, or rejects it with a code."""

    def __init__(self, level_speeds_m_s, deadband_m_s, unsupported_tol, yaw_rates_rad_s=None,
                 yaw_deadband_rad_s=None, arcs=None):
        speeds = list(level_speeds_m_s)
        if not speeds or any(not (math.isfinite(s) and s > 0) for s in speeds) or \
                any(b <= a for a, b in zip(speeds, speeds[1:])):
            raise ValueError('speed levels must be positive, finite and strictly increasing')
        self.speeds = speeds
        self.deadband = float(deadband_m_s)
        self.tol = float(unsupported_tol)
        self.yaw_rates = None
        self.yaw_deadband = None
        if yaw_rates_rad_s is not None:
            rates = list(yaw_rates_rad_s)
            if not rates or any(not (math.isfinite(r) and r > 0) for r in rates) or \
                    any(b <= a for a, b in zip(rates, rates[1:])):
                raise ValueError('yaw rates must be positive, finite and strictly increasing')
            yd = yaw_deadband_rad_s
            if not (isinstance(yd, (int, float)) and math.isfinite(yd) and 0 < yd < rates[0]):
                raise ValueError('yaw_deadband_rad_s must be > 0 and below the slowest yaw rate')
            if yd <= self.tol:
                raise ValueError('yaw_deadband_rad_s must exceed unsupported_tol')
            self.yaw_rates = rates
            self.yaw_deadband = float(yd)
        self.arcs = None                  # [(speed m/s, signed yaw rate rad/s)], forward arcs
        if arcs is not None:
            if self.yaw_rates is None:
                raise ValueError('arcs need yaw_rates_rad_s (steering is on top of turning)')
            arcs = [tuple(a) for a in arcs]
            if not arcs or any(len(a) != 2 or not all(math.isfinite(v) for v in a) or
                               a[0] <= 0 or abs(a[1]) <= self.tol for a in arcs):
                raise ValueError('every arc needs a speed > 0 and a yaw rate above '
                                 'unsupported_tol')
            if len(set(arcs)) != len(arcs):
                raise ValueError('duplicate arcs')
            self.arcs = arcs

    def map(self, linear, angular):
        """(Intent or None, rejection code or None). linear/angular: (x, y, z) tuples."""
        vals = tuple(linear) + tuple(angular)
        if len(vals) != 6 or not all(isinstance(v, (int, float)) and not isinstance(v, bool)
                                     and math.isfinite(v) for v in vals):
            return None, NONFINITE
        vx, vy, vz = linear
        wx, wy, wz = angular
        if abs(vy) > self.tol:
            return None, UNSUPPORTED_LATERAL
        if self.yaw_rates is None:
            if abs(wz) > self.tol:
                return None, UNSUPPORTED_YAW
        elif self.arcs is None and abs(wz) > self.tol and abs(vx) > self.tol:
            return None, COMBINED
        if abs(vz) > self.tol or abs(wx) > self.tol or abs(wy) > self.tol:
            return None, UNSUPPORTED_OTHER
        if self.arcs is not None and abs(wz) > self.tol and abs(vx) > self.tol:
            return self._arc(vx, wz), None
        if self.yaw_rates is not None and abs(wz) > self.tol:
            rate = abs(wz)
            if rate < self.yaw_deadband:
                return STOP, None
            allowed = [i for i, r in enumerate(self.yaw_rates) if r <= rate + 1e-12]
            if not allowed:
                return Intent(STOPPED, None, rate, 0.0, TURN), None
            i = allowed[-1]
            return Intent(FORWARD if wz > 0 else REVERSE, i, rate, self.yaw_rates[i], TURN), None
        speed = abs(vx)
        if speed < self.deadband:
            return STOP, None
        allowed = [i for i, s in enumerate(self.speeds) if s <= speed + 1e-12]
        if not allowed:
            # above the deadband but slower than the slowest validated level: a valid request
            # that is honoured as a stop (never faster than asked); the request is recorded
            return Intent(STOPPED, None, speed, 0.0), None
        i = allowed[-1]
        return Intent(FORWARD if vx > 0 else REVERSE, i, speed, self.speeds[i]), None

    def _arc(self, vx, wz):
        """The Intent for a combined command: the arc that turns most among those that bend the
        same way and are not faster than asked in either component, else a stop."""
        speed, rate = abs(vx), abs(wz)
        allowed = [i for i, (v, w) in enumerate(self.arcs)
                   if (w > 0) == (vx * wz > 0) and v <= speed + 1e-12 and abs(w) <= rate + 1e-12]
        if not allowed:
            return Intent(STOPPED, None, speed, 0.0, ARC)
        i = max(allowed, key=lambda k: abs(self.arcs[k][1]))
        return Intent(FORWARD if vx > 0 else REVERSE, i, speed, self.arcs[i][0], ARC)


class CommandLease:
    """Renewable operator intent with a monotonic lease and a windowed receive-rate limit.

    Rate rule (replaces a per-pair minimum spacing, which rejected normal 10 Hz heartbeats that
    arrived bunched after a delivery stall: Cloud shadow session 2026-10-13, RTF 0.20). Every
    received message, accepted or rejected, is counted at its receipt time `wall`; a message is
    rejected (RATE_EXCEEDED, intent STOP, no lease renewal) when either
      - more than max_rate_hz * rate_window_s messages fall in (wall - rate_window_s, wall]: a
        sustained flood, e.g. a teleop that publishes every auto-repeated key (25-40 Hz), or
      - more than max_burst messages fall in (wall - burst_window_s, wall]: an instantaneous
        burst no bunched heartbeat stream produces.
    Delivery jitter moves messages in time but adds none, so a 10 Hz stream stays near 10 per
    window whatever the jitter."""

    def __init__(self, mapper, lease_s, max_rate_hz, rate_window_s, burst_window_s, max_burst):
        self.mapper = mapper
        self.lease_s = float(lease_s)
        self.rate_window_s = float(rate_window_s)
        self.max_in_window = float(max_rate_hz) * self.rate_window_s
        self.burst_window_s = float(burst_window_s)
        self.max_burst = int(max_burst)
        self._recv = collections.deque()    # receipt walls within the last rate_window_s
        self.intent = STOP
        self.last_valid_wall = None
        self.rejections = {}
        self.accepted = 0

    def _reject(self, code):
        self.rejections[code] = self.rejections.get(code, 0) + 1
        return code

    def _rate_exceeded(self, wall):
        """Count this receipt; True if the sustained or the burst cap is exceeded."""
        self._recv.append(wall)
        while self._recv and self._recv[0] <= wall - self.rate_window_s + 1e-9:
            self._recv.popleft()
        if len(self._recv) > self.max_in_window + 1e-9:
            return True
        burst = sum(1 for t in self._recv if t > wall - self.burst_window_s + 1e-9)
        return burst > self.max_burst

    def on_command(self, wall, linear, angular):
        """Process one received command (receipt time `wall`). Returns a rejection code or None.

        A rejected command does NOT renew the lease and sets the intent to STOP: an invalid
        message never leaves an earlier non-zero intent active."""
        if self._rate_exceeded(wall):
            self.intent = STOP
            return self._reject(RATE_EXCEEDED)
        intent, code = self.mapper.map(linear, angular)
        if code is not None:
            self.intent = STOP
            return self._reject(code)
        self.intent = intent
        self.last_valid_wall = wall
        self.accepted += 1
        return None

    def current(self, now_wall):
        """(Intent, reason). reason: None, 'no_command_yet' or 'lease_expired' (intent = STOP)."""
        if self.last_valid_wall is None:
            return STOP, 'no_command_yet'
        if now_wall - self.last_valid_wall > self.lease_s:
            return STOP, 'lease_expired'
        return self.intent, None

    def clear(self):
        """Forget the intent (used on disarm, fault and reset: re-arming needs fresh input)."""
        self.intent = STOP
        self.last_valid_wall = None


__all__ = ['FORWARD', 'REVERSE', 'STOPPED', 'Intent', 'STOP', 'CommandMapper', 'CommandLease',
           'rep103_to_base', 'base_to_rep103', 'NONFINITE', 'UNSUPPORTED_LATERAL',
           'UNSUPPORTED_YAW', 'UNSUPPORTED_OTHER', 'RATE_EXCEEDED', 'COMBINED', 'WALK', 'TURN',
           'ARC']
