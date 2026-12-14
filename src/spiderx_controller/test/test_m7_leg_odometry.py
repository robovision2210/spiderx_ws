"""M7 leg odometry: the planar rigid fit, pose composition, stance selection and the integrated
pose on synthetic feet, on the designed M5.5 gaits (REAL geometry) and through forward kinematics
of a real crawl template's joint waypoints; the ROS node on a private context.

Offline only: no simulator. The live accuracy against Gazebo ground truth is measured by the M7
drift run, not here.
"""

import math
import random

import m55_fixtures as fx
import pytest

from spiderx_controller import leg_kinematics as lk
from spiderx_controller import m55_crawl as cr
from spiderx_controller import m55_locomotion as loc
from spiderx_controller import m7_leg_odometry as lo


@pytest.fixture(scope='module')
def cfg():
    return fx.config()


@pytest.fixture(scope='module')
def designer():
    return cr.load_designer()


@pytest.fixture(scope='module')
def geoms():
    return lk.load_all_geometries()


# ==================================================================== geometry helpers
def test_rigid_fit_recovers_a_planar_motion_exactly():
    rng = random.Random(7)
    for _ in range(50):
        n = rng.choice((2, 3, 4))
        pts = [(rng.uniform(-0.2, 0.2), rng.uniform(-0.2, 0.2)) for _ in range(n)]
        dx, dy, dyaw = rng.uniform(-0.01, 0.01), rng.uniform(-0.01, 0.01), rng.uniform(-0.5, 0.5)
        c, s = math.cos(dyaw), math.sin(dyaw)
        prev = [(c * x - s * y + dx, s * x + c * y + dy) for x, y in pts]
        fx_, fy_, fyaw, rms = lo.rigid_fit_2d(pts, prev)
        assert (fx_, fy_, fyaw) == pytest.approx((dx, dy, dyaw), abs=1e-12) and rms < 1e-12


def test_rigid_fit_needs_two_pairs():
    with pytest.raises(lo.LegOdometryError):
        lo.rigid_fit_2d([(0.0, 0.0)], [(0.0, 0.0)])
    with pytest.raises(lo.LegOdometryError):
        lo.rigid_fit_2d([(0.0, 0.0), (1.0, 0.0)], [(0.0, 0.0)])


def test_compose_and_relative_are_inverse():
    a, step = (0.3, -0.2, 2.9), (0.01, 0.02, 0.5)
    b = lo.compose(a, step)
    assert lo.relative(a, b) == pytest.approx(step, abs=1e-12)
    assert -math.pi < b[2] <= math.pi                       # wrapped
    assert lo.wrap(math.pi) == pytest.approx(math.pi)
    assert lo.wrap(-math.pi) == pytest.approx(math.pi)


# ==================================================================== synthetic feet
TIPS = {'front_left': (-0.0335, 0.0423, -0.0545), 'front_right': (0.1359, 0.0423, -0.0545),
        'rear_left': (-0.0335, -0.1459, -0.0545), 'rear_right': (0.1359, -0.1459, -0.0545)}


def body_frame(pose, world_feet):
    x, y, yaw = pose
    c, s = math.cos(yaw), math.sin(yaw)
    out = {}
    for leg, (fx_, fy_, fz) in world_feet.items():
        dx, dy = fx_ - x, fy_ - y
        out[leg] = (c * dx + s * dy, -s * dx + c * dy, fz)
    return out


def bare(stance_height_m=lo.STANCE_HEIGHT_M):
    """A LegOdometry for update_feet only (no geometry)."""
    return lo.LegOdometry({leg: type('G', (), {'joint_names': ()})() for leg in lk.ALL_LEGS},
                          stance_height_m)


def test_world_fixed_feet_give_the_body_motion_exactly():
    odo = bare()
    for k in range(101):                                   # body moves along an arc
        t = k / 100
        pose = (0.02 * math.sin(t), 0.05 * t, 0.3 * t)
        step = odo.update_feet(t, body_frame(pose, TIPS))
        assert (step is None) == (k == 0)
    assert odo.pose == pytest.approx((0.02 * math.sin(1.0), 0.05, 0.3), abs=1e-12)
    assert odo.stance_sizes == {4: 100} and odo.counts['updates'] == 100


def test_a_lifted_foot_is_excluded_and_its_motion_ignored():
    odo = bare()
    feet = dict(TIPS)
    odo.update_feet(0.0, body_frame((0, 0, 0), feet))
    feet['rear_left'] = (TIPS['rear_left'][0], TIPS['rear_left'][1] + 0.03, -0.0545 + 0.006)
    odo.update_feet(0.1, body_frame((0, 0, 0), feet))     # lifted: not in stance
    assert odo.stance == frozenset(TIPS) - {'rear_left'} and odo.pose == pytest.approx((0, 0, 0))


def test_fewer_than_two_stance_feet_skip_the_step():
    odo = bare()
    low = {leg: (x, y, z + (0.0 if leg == 'front_left' else 0.01))
           for leg, (x, y, z) in TIPS.items()}
    odo.update_feet(0.0, low)
    odo.update_feet(0.1, low)
    assert odo.counts['too_few_stance'] == 1 and odo.pose == (0.0, 0.0, 0.0)


def test_stance_height_must_be_positive():
    with pytest.raises(lo.LegOdometryError):
        bare(0.0)


# ==================================================================== the designed gaits
def run_cycle(cyc, hz=50.0, h=lo.STANCE_HEIGHT_M):
    odo = bare(h)
    n = int(round(cyc.cycle_s * hz))
    for i in range(n + 1):
        t = cyc.cycle_s * i / n
        odo.update_feet(t, cyc.foot_targets(t))
    return odo


@pytest.mark.parametrize('stride', [0.02, 0.06])
def test_a_designed_crawl_cycle_is_measured_within_half_a_percent(cfg, designer, stride):
    odo = run_cycle(designer.design(cfg.crawl_params(stride)))
    x, y, yaw = odo.pose
    assert odo.counts['too_few_stance'] == 0
    assert abs(y - stride) < 0.005 * stride and y < stride  # the bias shortens, never lengthens
    assert abs(x) < 0.001 * stride and abs(yaw) < 1e-4


@pytest.mark.parametrize('yaw', [0.1, 0.3])
def test_a_designed_turning_cycle_is_measured_within_half_a_percent(cfg, designer, yaw):
    cyc = designer.design_turn(loc.turn_params(cfg, yaw))
    odo = run_cycle(cyc)
    ex, ey, eyaw = cyc.pose(1.0)
    assert odo.counts['too_few_stance'] == 0
    assert abs(odo.pose[2] - eyaw) < 0.005 * yaw
    assert math.hypot(odo.pose[0] - ex, odo.pose[1] - ey) < 0.005 * math.hypot(ex, ey)


def test_the_stance_height_trades_bias_as_documented(cfg, designer):
    cyc = designer.design(cfg.crawl_params(0.04))
    err = {h: 0.04 - run_cycle(cyc, h=h).pose[1] for h in (0.0005, 0.001, 0.003)}
    assert 0 < err[0.0005] < err[0.001] < err[0.003]
    assert err[0.0005] < 0.004 * 0.04 and err[0.001] < 0.012 * 0.04


def test_forward_kinematics_of_a_real_crawl_template(cfg, designer, geoms):
    """The whole pipeline from joint angles: the 20 mm template's dispatched waypoints."""
    t = cr.build_template(designer, cfg.crawl_params(0.02))
    odo = lo.LegOdometry(geoms)
    names = list(t.joint_names)
    for p in t.points:
        odo.update(p['time_from_start_s'], names, p['positions'])
    x, y, yaw = odo.pose
    assert odo.counts['invalid'] == 0 and odo.counts['too_few_stance'] == 0
    assert abs(y - 0.02) < 0.01 * 0.02 and abs(x) < 2e-4 and abs(yaw) < 2e-3


# ==================================================================== input validation
def test_invalid_and_out_of_order_samples_are_counted(geoms):
    odo = lo.LegOdometry(geoms)
    names = lk.all_joint_names(geoms)
    zero = [0.0] * 12
    assert odo.update(1.0, names, zero) is None              # first sample
    assert odo.update(1.1, names, zero) == pytest.approx((0.0, 0.0, 0.0), abs=1e-15)
    odo.update(1.2, names[:-1], zero[:-1])                   # a joint missing
    odo.update(1.3, names, zero[:-1] + [float('nan')])       # non-finite
    odo.update(float('inf'), names, zero)                    # bad stamp
    odo.update(1.0, names, zero)                             # older than the last sample
    assert odo.counts['invalid'] == 3 and odo.counts['out_of_order'] == 1
    assert odo.counts['updates'] == 1 and odo.pose == pytest.approx((0, 0, 0), abs=1e-15)


def test_twist_window():
    w = lo.TwistWindow(0.05)
    assert w.due(0.0) and w.take(0.0, (0, 0, 0)) is None
    assert not w.due(0.03) and w.due(0.05)
    assert w.take(0.1, (0.0, 0.001, 0.01)) == pytest.approx((0.0, 0.01, 0.1))
    with pytest.raises(lo.LegOdometryError):
        lo.TwistWindow(0.0)


# ==================================================================== the ROS node
def test_the_node_publishes_odometry_without_tf(geoms):
    import rclpy
    from nav_msgs.msg import Odometry
    from rclpy.executors import SingleThreadedExecutor
    from sensor_msgs.msg import JointState
    from spiderx_controller import m7_rclpy
    ctx = rclpy.Context()
    rclpy.init(context=ctx)
    try:
        lon = m7_rclpy.LegOdometryNode(geoms, context=ctx, node_name='m7_lo_under_test')
        peer = rclpy.create_node('m7_lo_peer', context=ctx)
        got = []
        peer.create_subscription(Odometry, '/spiderx/leg_odometry', got.append, 10)
        pub = peer.create_publisher(JointState, '/joint_states', 10)
        ex = SingleThreadedExecutor(context=ctx)
        ex.add_node(lon.node)
        ex.add_node(peer)
        names = lk.all_joint_names(geoms)
        for k in range(40):
            m = JointState()
            m.header.stamp.sec, m.header.stamp.nanosec = 10 + k // 50, (k % 50) * 20_000_000
            m.name, m.position = names, [0.0] * 12
            pub.publish(m)
            for _ in range(5):
                ex.spin_once(timeout_sec=0.02)
        for _ in range(50):
            ex.spin_once(timeout_sec=0.02)
        assert got, 'no odometry received'
        o = got[-1]
        assert o.header.frame_id == 'odom' and o.child_frame_id == 'dummy_link'
        assert o.twist.twist.linear.x == 0.0 and o.twist.twist.angular.z == 0.0
        assert o.twist.covariance[0] == pytest.approx(2.5e-7)
        assert peer.count_publishers('/tf') == 0 and lon.published >= 1
        lon.close()
        peer.destroy_node()
    finally:
        rclpy.shutdown(context=ctx)
