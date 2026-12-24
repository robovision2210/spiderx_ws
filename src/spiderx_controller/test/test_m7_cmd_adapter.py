"""M9 Nav2 command adapter: the walk / turn / stop decision, clamping to the locomotion levels,
staleness, counters and validation; the ROS node on a private context (levels from a locomotion
status message, Nav2 commands in, pure commands out).

Offline only: no simulator, no locomotion node.
"""

import json
import time

import pytest

from spiderx_controller import m7_cmd_adapter as ca

WALK = (0.0010638297872340426, 0.001895734597156398, 0.00234375)
TURN = (0.005025, 0.009346, 0.012876)


def adapter(**kw):
    return ca.CmdAdapter(WALK, TURN, **kw)


def test_defaults():
    a = adapter()
    assert a.min_walk == pytest.approx(WALK[0] / 4) and a.min_turn == pytest.approx(TURN[0] / 4)
    assert a.describe()['schema'] == ca.SCHEMA


@pytest.mark.parametrize('v, w, expected', [
    (0.002, 0.0, (ca.WALK, 0.002, 0.0)),                 # within the levels: passed through
    (0.0001, 0.0, (ca.STOP, 0.0, 0.0)),                  # below the walk threshold
    (0.0005, 0.0, (ca.WALK, WALK[0], 0.0)),              # raised to the slowest level
    (0.01, 0.0, (ca.WALK, WALK[-1], 0.0)),               # capped at the fastest level
    (-0.002, 0.0, (ca.WALK, -0.002, 0.0)),               # backwards
    (0.0, 0.2, (ca.TURN, 0.0, TURN[-1])),                # pure rotation, capped
    (0.0, -0.002, (ca.TURN, 0.0, -TURN[0])),             # raised to the slowest turn
    (0.0, 0.0005, (ca.STOP, 0.0, 0.0)),                  # below the turn threshold
    (0.002, 0.004, (ca.WALK, 0.002, 0.0)),               # curvature 2 /m: walk, w dropped
    (0.002, 0.01, (ca.TURN, 0.0, 0.01)),                 # curvature 5 /m: turn instead
])
def test_decide(v, w, expected):
    kind, lx, az = adapter().decide(v, w)
    assert kind == expected[0]
    assert (lx, az) == pytest.approx(expected[1:])


def test_output_is_never_combined_and_stale_commands_stop():
    a = adapter(timeout_s=1.0)
    assert a.output(0.0) == (ca.STOP, 0.0, 0.0)          # nothing received yet
    a.on_nav(10.0, 0.002, 0.004)
    kind, lx, az = a.output(10.5)
    assert kind == ca.WALK and lx != 0.0 and az == 0.0
    assert a.output(11.1) == (ca.STOP, 0.0, 0.0)         # older than timeout_s
    assert a.counts['stale'] == 1 and a.counts['angular_dropped'] == 1
    a.on_nav(12.0, float('nan'), 0.0)
    assert a.output(12.1) == (ca.STOP, 0.0, 0.0) and a.counts['nonfinite'] == 1


def test_raised_commands_are_counted():
    a = adapter()
    a.on_nav(0.0, 0.0005, 0.0)
    a.output(0.1)
    a.on_nav(0.2, 0.0, 0.002)
    a.output(0.3)
    assert a.counts['raised_to_slowest'] == 2


@pytest.mark.parametrize('walk, turn, kw', [
    ((), TURN, {}), (WALK, (0.01, 0.005), {}), ((0.0, 0.001), TURN, {}),
    (WALK, TURN, {'timeout_s': 0.0}), (WALK, TURN, {'max_walk_curvature': -1.0}),
    (WALK, TURN, {'min_walk_m_s': float('nan')})])
def test_bad_configuration_is_refused(walk, turn, kw):
    with pytest.raises(ca.AdapterError):
        ca.CmdAdapter(walk, turn, **kw)


# ==================================================================== steering (opt-in)
# (speed m/s, signed yaw rate rad/s): curvatures -3.33, -1.67, +1.67, +3.33 1/m
ARCS = ((0.00185, -0.00617), (0.00192, -0.0032), (0.00226, 0.00377), (0.00219, 0.0073))


@pytest.mark.parametrize('v, w, expected', [
    (0.002, 0.0, (ca.WALK, 0.002, 0.0)),
    (0.002, 0.0014, (ca.WALK, 0.002, 0.0)),              # 0.7 /m: straight is closer
    (0.002, 0.0020, (ca.ARC, *ARCS[2])),                 # 1.0 /m: the wide left curve
    (0.002, -0.0045, (ca.ARC, *ARCS[1])),                # -2.25 /m: the wide right curve
    (0.002, 0.0060, (ca.ARC, *ARCS[3])),                 # 3 /m: the tight left curve
    (0.0005, -0.0019, (ca.ARC, *ARCS[0])),               # -3.8 /m, slow: at the arc's own speed
    (-0.002, 0.0060, (ca.ARC, -ARCS[0][0], -ARCS[0][1])),   # backwards, CCW: the right curve
    (-0.002, -0.0060, (ca.ARC, -ARCS[3][0], -ARCS[3][1])),  # backwards, CW: the left curve
    (0.002, 0.01, (ca.TURN, 0.0, 0.01)),                 # above max_walk_curvature: as before
    (0.0, -0.002, (ca.TURN, 0.0, -TURN[0])),
    (0.0001, 0.0, (ca.STOP, 0.0, 0.0)),
])
def test_decide_with_arcs(v, w, expected):
    kind, lx, az = adapter(arcs=ARCS).decide(v, w)
    assert kind == expected[0]
    assert (lx, az) == pytest.approx(expected[1:])


def test_arc_outputs_are_counted_and_described():
    a = adapter(arcs=ARCS)
    a.on_nav(0.0, 0.002, 0.006)
    assert a.output(0.1) == (ca.ARC, *ARCS[3])
    assert a.counts['arc'] == 1 and a.counts['angular_dropped'] == 0
    assert a.describe()['arcs'] == [list(x) for x in ARCS]
    assert 'arcs' not in adapter().describe() and 'arc' not in adapter().counts


@pytest.mark.parametrize('arcs', [(), ((0.002,),), ((0.0, 0.01),), ((0.002, 0.0),),
                                  ((0.002, float('nan')),)])
def test_bad_arcs_are_refused(arcs):
    with pytest.raises(ca.AdapterError):
        adapter(arcs=arcs)


# ==================================================================== the ROS node
def test_the_node_takes_the_arcs_from_the_locomotion_status():
    import types
    from spiderx_controller import m7_rclpy
    log = types.SimpleNamespace(info=lambda *_: None)
    p = {k: v for k, v in m7_rclpy.CmdAdapterNode.PARAMS.items()}
    st = {'levels_m_s': list(WALK), 'turning': {'rates_rad_s': list(TURN)}}

    def ready(status):
        nd = m7_rclpy.CmdAdapterNode.__new__(m7_rclpy.CmdAdapterNode)
        nd.adapter, nd.p, nd.levels_problem = None, p, None
        nd.node = types.SimpleNamespace(get_logger=lambda: log)
        nd._on_status(types.SimpleNamespace(data=json.dumps(status)))
        return nd.adapter
    assert ready(st).arcs is None
    st['steering'] = {'arcs': [{'speed_m_s': v, 'rate_rad_s': w} for v, w in ARCS]}
    assert ready(st).arcs == ARCS


def test_the_node_waits_for_levels_then_publishes_pure_commands():
    import rclpy
    from geometry_msgs.msg import Twist
    from rclpy.executors import SingleThreadedExecutor
    from std_msgs.msg import String
    from spiderx_controller import m55_contract as c55
    from spiderx_controller import m7_rclpy
    ctx = rclpy.Context()
    rclpy.init(context=ctx)
    try:
        node = m7_rclpy.CmdAdapterNode(context=ctx, node_name='m7_adapter_under_test')
        peer = rclpy.create_node('m7_adapter_peer', context=ctx)
        out = []
        peer.create_subscription(Twist, '/cmd_vel', out.append, 10)
        status = peer.create_publisher(String, c55.STATUS_TOPIC, 10)
        nav = peer.create_publisher(Twist, '/cmd_vel_nav', 10)
        ex = SingleThreadedExecutor(context=ctx)
        ex.add_node(node.node)
        ex.add_node(peer)

        def spin(seconds):
            end = time.monotonic() + seconds
            while time.monotonic() < end:
                ex.spin_once(timeout_sec=0.01)
        spin(0.5)
        assert not out and node.adapter is None              # no levels: nothing published
        status.publish(String(data=json.dumps({'levels_m_s': list(WALK)})))
        spin(0.3)
        assert node.adapter is None and 'without --turning' in node.levels_problem
        status.publish(String(data=json.dumps({'levels_m_s': list(WALK),
                                               'turning': {'rates_rad_s': list(TURN)}})))
        spin(0.3)
        assert node.adapter is not None
        cmd = Twist()
        cmd.linear.x, cmd.angular.z = 0.0015, 0.001
        for _ in range(10):
            nav.publish(cmd)
            spin(0.1)
        walks = [m for m in out if m.linear.x != 0.0]
        assert walks and all(m.angular.z == 0.0 and m.linear.x == 0.0015 for m in walks)
        cmd.linear.x, cmd.angular.z = 0.0, -0.02
        for _ in range(10):
            nav.publish(cmd)
            spin(0.1)
        assert out[-1].linear.x == 0.0 and out[-1].angular.z == -TURN[-1]
        assert all(m.linear.x == 0.0 or m.angular.z == 0.0 for m in out)     # never combined
        st = node.status()
        assert st['ready'] and st['counts']['walk'] > 0 and st['counts']['turn'] > 0
        node.close()
        peer.destroy_node()
    finally:
        rclpy.shutdown(context=ctx)
