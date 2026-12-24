"""The run driver's whole drive sequence (scripts/m7/m7_run.py) against the REAL locomotion session
with synthetic libraries and the dispatching fake: wait, settle, arm, every plan segment, stop,
disarm. No ROS graph, no simulator; the M5.5 gate is enabled inside this process only.

Needs the workspace installation sourced (spiderx_controller), as the other direct suites.
"""
import argparse
import json
import os
import sys
import types

import pytest

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
sys.path.insert(0, os.path.join(HERE, '..', '..', 'src', 'spiderx_controller', 'test'))
pytest.importorskip('spiderx_controller')
import m55_fixtures as fx  # noqa: E402
import m7_run as mr  # noqa: E402
import test_m55_steering as ts  # noqa: E402
import test_m55_turning as tt  # noqa: E402
from spiderx_controller import m55_contract as c55  # noqa: E402
from spiderx_controller import m55_fake as fk  # noqa: E402
from spiderx_controller import m55_locomotion as loc  # noqa: E402


class Twist:
    def __init__(self):
        self.linear = types.SimpleNamespace(x=0.0, y=0.0, z=0.0)
        self.angular = types.SimpleNamespace(x=0.0, y=0.0, z=0.0)


class Service:
    """A Trigger client answered by the session at once."""

    def __init__(self, name, world):
        self.name, self.world = name, world

    def service_is_ready(self):
        return True

    def call_async(self, _):
        ok, msg = self.world.request(self.name)
        res = types.SimpleNamespace(success=ok, message=msg)
        return types.SimpleNamespace(done=lambda: True, result=lambda: res)


def drive(tmp_path, monkeypatch, plan, steering=True):
    monkeypatch.setattr(c55, 'M55_LOCOMOTION_DISPATCH_ENABLED', True)      # this test only
    cfg = fx.config()
    lib, tlib = fx.synthetic_library(), tt.synthetic_turn_library()
    kw = {'turn_library': tlib, 'turn_config': loc.load_turn_config(cfg, fx.CONFIG_DIR)}
    prints = lib.fingerprints | tlib.fingerprints
    alib = loc.ArcLibrary([ts.synthetic_arc_template(y) for y in (0.1, -0.2, 0.2, -0.1)], 0.2)
    if steering:
        kw.update(arc_library=alib, steer_config=loc.load_steer_config(cfg, fx.CONFIG_DIR))
        prints = prints | alib.fingerprints
    plant = fk.FakeLocomotionTransport(
        types.SimpleNamespace(fingerprints=prints, joint_names=lib.joint_names),
        lib.boundary_positions(0, 0), use_sim=True)
    s = loc.LocomotionSession(cfg, lib, plant, **kw)
    world = fk.FakeWorld(s, plant)

    clock = types.SimpleNamespace(monotonic=lambda: world.wall)
    monkeypatch.setattr(mr, 'time', clock)
    d = mr.Driver.__new__(mr.Driver)
    # every attribute Driver.__init__ sets before it creates its ROS node
    d.args = argparse.Namespace(level=-1, max_travel_m=1.0, wall_cap_s=5400.0, save_map=False)
    d.mode, d.plan, d.goals, d.goal_results = 'drive', mr.parse_plan(plan), [], []
    d.Twist, d.Trigger = Twist, types.SimpleNamespace(Request=lambda: None)
    pose = {'xy': (0.0, 0.0), 'z': 0.0545, 'yaw': 0.0, 'roll': 0.0, 'pitch': 0.0, 'tilt': 0.0}
    d.m55r = types.SimpleNamespace(body_pose_sample=lambda tr, c: ((), pose))
    d.rec, d.cfg, d.t0_wall = mr.Recorder(str(tmp_path)), cfg, world.wall
    d.done = d.status = d.status_wall = d.status_key = d.gt = d.clock_s = None
    d.arm_gt = d.arm_rejections = d.arm_wall = d.levels = d.post_until = d.map_saved = None
    d.interrupted, d.phase, d.arcs = False, 'wait_status', {}
    d.status_rec_wall, d.gt_last_rec, d.gt_window = 0.0, -1e9, []
    d.gt_bad = d.bad_samples = d.seg_i = 0
    d.seg_c0, d.calls, d.counts = None, {}, {}
    d.clients = {n: Service(n, world) for n in ('arm', 'stop', 'disarm', 'estop')}

    def publish(tw):
        world.cmd = (tw.linear.x, tw.linear.y, tw.angular.z)
    d.cmd_pub = types.SimpleNamespace(publish=publish)
    for k in range(40000):                       # 0.05 s each
        world.tick()
        sec = int(world.sim)
        stamp = types.SimpleNamespace(sec=sec, nanosec=int((world.sim - sec) * 1e9))
        tf = types.SimpleNamespace(header=types.SimpleNamespace(stamp=stamp))
        d._on_gt(types.SimpleNamespace(transforms=[tf]))
        if k % 4 == 0:                           # 5 Hz, as text, like the node's topic
            d._on_status(types.SimpleNamespace(data=json.dumps(s.status(world.wall))))
        if k % 2 == 0:
            d._tick()
        if d.done is not None:
            break
    d.rec.close()
    with open(os.path.join(str(tmp_path), 'events.jsonl')) as f:
        events = [json.loads(line) for line in f]
    names = [('walk', lib), ('turn', tlib), ('arc', alib)]
    walked = []                                  # (family, level, direction) per goal, collapsed
    for g in plant.goals:
        fam, = [n for n, lb in names if g.fingerprint in lb.fingerprints]
        walked.append((fam, g.level, g.direction))
    assert len(walked) % 9 == 0
    cycles = [walked[i] for i in range(0, len(walked), 9)]
    assert all(walked[i] == cycles[i // 9] for i in range(len(walked)))    # whole cycles only
    return d, s, events, cycles


def test_the_curve_plan_walks_exactly_its_cycles(tmp_path, monkeypatch):
    d, s, events, cycles = drive(tmp_path, monkeypatch, 'l1,L2,R3,r1,w1,l-1')
    assert d.done == (0, 'complete') and s.state == loc.DISARMED and s.b == 0
    assert cycles == ([('arc', 2, 1)] + [('arc', 3, 1)] * 2 + [('arc', 0, 1)] * 3 +
                      [('arc', 1, 1), ('walk', 2, 1), ('arc', 2, -1)])
    starts = [(e['segment'], e['direction'], e['cycles']) for e in events
              if e['event'] == 'segment_start']
    assert starts == [tuple(x) for x in d.plan]
    assert s.arc_cycles == 6 and s.cycles == 1 and not s.lease.rejections


@pytest.mark.parametrize('steering', [True, False])
def test_the_walking_and_turning_plan_is_as_before(tmp_path, monkeypatch, steering):
    d, _, _, cycles = drive(tmp_path, monkeypatch, 'w2,t1,w1,t-2', steering)
    assert d.done == (0, 'complete')
    assert cycles == [('walk', 2, 1)] * 2 + [('turn', 2, 1), ('walk', 2, 1)] + \
        [('turn', 2, -1)] * 2


def test_a_curve_plan_without_steering_ends_before_arming(tmp_path, monkeypatch):
    d, s, events, cycles = drive(tmp_path, monkeypatch, 'l1,w1', steering=False)
    assert d.done[0] == 3 and 'arc_left' in d.done[1] and not cycles
    assert not any(e['event'] == 'request' for e in events)
