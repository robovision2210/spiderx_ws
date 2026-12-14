"""M7 leg odometry for SpiderX (SIMULATION scope): the body's planar motion from the measured
joint angles alone, assuming that the stance feet do not slip.

Pure Python (no ROS graph); the node is m7_rclpy.LegOdometryNode.

Method
------
* Foot tips by forward kinematics (leg_kinematics.forward_tip_poe, the M3-validated URDF chain) in
  base_link (= dummy_link: +x robot right, +y robot front, +z up; NOT REP-103).
* Stance: the feet within stance_height_m of the lowest foot (base_link z). The M5.5 gaits lift one
  foot at a time (lift_m apex, a 1 - cos profile), so three or four feet are in stance; a swing
  foot near lift-off or touch-down (below stance_height_m) is still counted as stance, which is
  the method's main bias: on the designed M5.5 gaits it shortens a cycle's distance and yaw by
  ~0.3 % at 0.5 mm, ~1 % at 1 mm (checked offline, test_m7_leg_odometry.py).
* Between two samples the stance feet common to both are fixed in the world, so their base_link
  positions satisfy p_i(t-1) = dT p_i(t), with dT = T(t-1)^-1 T(t) the body motion. dT (x, y, yaw)
  is the least-squares 2D rigid fit (Kabsch) of the xy positions. With fewer than two common
  stance feet the step is skipped and counted: no motion is invented.
* T(t) = T(t-1) dT: the planar pose of dummy_link in the leg-odometry frame, which starts at the
  identity.

Assumptions (not checked here): flat ground, no slip, point feet at the derived tips, a level body
(roll and pitch ignored). Non-claims: no hardware, no slip detection beyond the residual report,
no 3D odometry, no claim of accuracy beyond what a run's evidence measures.
"""

import math

from spiderx_controller import leg_kinematics as lk

SCHEMA = 'spiderx.m7.leg_odometry/1'
STANCE_HEIGHT_M = 0.0005        # a foot more than this above the lowest foot is in swing
MIN_STANCE = 2                  # a planar rigid fit needs two points


class LegOdometryError(ValueError):
    pass


def _finite(v):
    return isinstance(v, (int, float)) and not isinstance(v, bool) and math.isfinite(v)


def wrap(a):
    """Angle in (-pi, pi]."""
    a = math.fmod(a, 2.0 * math.pi)
    if a <= -math.pi:
        a += 2.0 * math.pi
    elif a > math.pi:
        a -= 2.0 * math.pi
    return a


def compose(pose, step):
    """pose (x, y, yaw) followed by step (dx, dy, dyaw) expressed in pose's frame."""
    x, y, yaw = pose
    dx, dy, dyaw = step
    c, s = math.cos(yaw), math.sin(yaw)
    return (x + c * dx - s * dy, y + s * dx + c * dy, wrap(yaw + dyaw))


def relative(a, b):
    """a^-1 b: pose b expressed in pose a's frame (x, y, yaw)."""
    dx, dy = b[0] - a[0], b[1] - a[1]
    c, s = math.cos(a[2]), math.sin(a[2])
    return (c * dx + s * dy, -s * dx + c * dy, wrap(b[2] - a[2]))


def rigid_fit_2d(cur, prev):
    """Least-squares planar rigid motion (dx, dy, dyaw) with R(dyaw) cur_i + (dx, dy) ~= prev_i,
    and the RMS residual (m). cur, prev: equal-length sequences of (x, y), at least two."""
    n = len(cur)
    if n < MIN_STANCE or n != len(prev):
        raise LegOdometryError(f'a planar rigid fit needs >= {MIN_STANCE} point pairs')
    ax = sum(p[0] for p in cur) / n
    ay = sum(p[1] for p in cur) / n
    bx = sum(p[0] for p in prev) / n
    by = sum(p[1] for p in prev) / n
    dot = cross = 0.0
    for a, b in zip(cur, prev):
        ux, uy, vx, vy = a[0] - ax, a[1] - ay, b[0] - bx, b[1] - by
        dot += ux * vx + uy * vy
        cross += ux * vy - uy * vx
    yaw = math.atan2(cross, dot)
    c, s = math.cos(yaw), math.sin(yaw)
    tx, ty = bx - (c * ax - s * ay), by - (s * ax + c * ay)
    sq = sum((c * a[0] - s * a[1] + tx - b[0]) ** 2 + (s * a[0] + c * a[1] + ty - b[1]) ** 2
             for a, b in zip(cur, prev))
    return tx, ty, yaw, math.sqrt(sq / n)


class LegOdometry:
    """Integrates the planar body pose from joint-state samples (see the module docstring)."""

    def __init__(self, geoms, stance_height_m=STANCE_HEIGHT_M):
        if not (_finite(stance_height_m) and stance_height_m > 0):
            raise LegOdometryError('stance_height_m must be a positive number')
        self.geoms = geoms
        self.legs = tuple(lk.ALL_LEGS)
        self.leg_joints = {leg: tuple(geoms[leg].joint_names) for leg in self.legs}
        self.joint_names = tuple(n for leg in self.legs for n in self.leg_joints[leg])
        self.stance_height_m = float(stance_height_m)
        self.pose = (0.0, 0.0, 0.0)
        self.stamp = None
        self.feet = None
        self.stance = frozenset()
        self.counts = {'samples': 0, 'updates': 0, 'invalid': 0, 'out_of_order': 0,
                       'too_few_stance': 0}
        self.stance_sizes = {}          # {number of common stance feet: steps}
        self.max_rms_m = 0.0

    # ------------------------------------------------------------------ kinematics
    def tips(self, q):
        """{leg: (x, y, z)} foot tips in base_link for joint positions q ({name: rad})."""
        return {leg: tuple(lk.forward_tip_poe(self.geoms[leg],
                                              [q[n] for n in self.leg_joints[leg]]))
                for leg in self.legs}

    def stance_of(self, feet):
        zmin = min(f[2] for f in feet.values())
        return frozenset(leg for leg, f in feet.items() if f[2] <= zmin + self.stance_height_m)

    # ------------------------------------------------------------------ updates
    def update(self, stamp, names, positions):
        """One joint-state sample (stamp in s, e.g. sim time). Returns the body step
        (dx, dy, dyaw) in the previous body frame, or None (first sample, skipped, invalid)."""
        self.counts['samples'] += 1
        names, positions = list(names), list(positions)
        if len(names) != len(positions) or not _finite(stamp):
            self.counts['invalid'] += 1
            return None
        q = dict(zip(names, positions))
        if any(n not in q or not _finite(q[n]) for n in self.joint_names):
            self.counts['invalid'] += 1
            return None
        if self.stamp is not None and stamp < self.stamp:
            self.counts['out_of_order'] += 1
            return None
        return self.update_feet(stamp, self.tips(q))

    def update_feet(self, stamp, feet):
        """One sample of foot positions ({leg: (x, y, z)} in base_link)."""
        stance = self.stance_of(feet)
        prev_feet, prev_stance = self.feet, self.stance
        self.feet, self.stance, self.stamp = feet, stance, stamp
        if prev_feet is None:
            return None
        common = sorted(stance & prev_stance)
        if len(common) < MIN_STANCE:
            self.counts['too_few_stance'] += 1
            return None
        dx, dy, dyaw, rms = rigid_fit_2d([feet[leg][:2] for leg in common],
                                         [prev_feet[leg][:2] for leg in common])
        self.max_rms_m = max(self.max_rms_m, rms)
        self.stance_sizes[len(common)] = self.stance_sizes.get(len(common), 0) + 1
        self.pose = compose(self.pose, (dx, dy, dyaw))
        self.counts['updates'] += 1
        return dx, dy, dyaw

    def summary(self):
        return {'schema': SCHEMA, 'pose_xy_yaw': list(self.pose), 'counts': dict(self.counts),
                'stance_sizes': {str(k): v for k, v in sorted(self.stance_sizes.items())},
                'max_rms_m': self.max_rms_m, 'stance_height_m': self.stance_height_m,
                'frame': 'dummy_link (base_link axes: +x robot right, +y robot front)'}


class TwistWindow:
    """The body twist over a publishing period: the relative pose between the pose at the last
    publication and now, divided by the elapsed stamp time (body frame of the last publication).
    """

    def __init__(self, period_s):
        if not (_finite(period_s) and period_s > 0):
            raise LegOdometryError('period_s must be a positive number')
        self.period_s = float(period_s)
        self.last = None                # (stamp, pose)

    def due(self, stamp):
        return self.last is None or stamp - self.last[0] >= self.period_s - 1e-9

    def take(self, stamp, pose):
        """(vx, vy, wz) since the last take, or None for the first take."""
        last, self.last = self.last, (stamp, pose)
        if last is None or stamp <= last[0]:
            return None
        dx, dy, dyaw = relative(last[1], pose)
        dt = stamp - last[0]
        return dx / dt, dy / dt, dyaw / dt


__all__ = ['LegOdometry', 'LegOdometryError', 'TwistWindow', 'rigid_fit_2d', 'compose',
           'relative', 'wrap', 'SCHEMA', 'STANCE_HEIGHT_M']
