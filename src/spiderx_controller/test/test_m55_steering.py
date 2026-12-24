"""M5.5 opt-in walking along curves (steering): the arc library, the combined /cmd_vel mapping, the
session's third gait family (synthetic libraries, the dispatching fake and shadow mode), the
config loader and the node's opt-in. The real arc templates are tested in test_m55_arc_gait.py.

Offline only: no ROS graph, no simulator. Without steering nothing may change: linear.x together
with angular.z stays rejected, and the turning and walking tests are untouched.
"""

import copy
import math
import types

import m55_fixtures as fx
import pytest
import test_m55_turning as tt
import yaml

from spiderx_controller import m55_command as cmd
from spiderx_controller import m55_contract as c55
from spiderx_controller import m55_crawl as cr
from spiderx_controller import m55_fake as fk
from spiderx_controller import m55_locomotion as loc
from spiderx_controller import m7_cmd_adapter as ca


@pytest.fixture(scope='module')
def cfg():
    return fx.config()


@pytest.fixture(scope='module')
def tcfg(cfg):
    return loc.load_turn_config(cfg, fx.CONFIG_DIR)


@pytest.fixture(scope='module')
def scfg(cfg):
    return loc.load_steer_config(cfg, fx.CONFIG_DIR)


@pytest.fixture
def gate_on(monkeypatch):
    monkeypatch.setattr(c55, 'M55_LOCOMOTION_DISPATCH_ENABLED', True)      # tests only


# ==================================================================== libraries
def synthetic_arc_template(yaw, stride=0.06, amp=None):
    """A synthetic forward arc: the fixture's shape with an amplitude of its own (so no goal
    equals a walking, turning or other arc goal), ArcParams and (x, y, yaw) bodies along it."""
    t = fx.synthetic_template(stride, amp=0.25 + yaw if amp is None else amp)
    params = cr.ArcParams(stride, yaw, 0.012, 0.5, 0.6, 0.02, 0.015, 0.25, 0.9, 0.1, 0.02, 0.002)
    P = len(fx.PHASES)
    r = stride / yaw
    body = [(-r * (1 - math.cos(yaw * k / P)), r * math.sin(yaw * k / P), yaw * k / P)
            for k in range(P + 1)]
    report = dict(t.report, schema=cr.ARC_SCHEMA)
    return cr.CrawlTemplate(params, 1, list(t.joint_names), t.points, report, t.boundaries,
                            list(t.phase_info), body)


@pytest.fixture(scope='module')
def lib():
    return fx.synthetic_library()


@pytest.fixture(scope='module')
def tlib():
    return tt.synthetic_turn_library()


@pytest.fixture(scope='module')
def alib():
    return loc.ArcLibrary([synthetic_arc_template(y) for y in (0.1, -0.2, 0.2, -0.1)], 0.2)


RIGHT_TIGHT, RIGHT, LEFT, LEFT_TIGHT = range(4)


def test_the_arc_library(alib, lib, tlib):
    assert alib.yaws_rad == [-0.2, -0.1, 0.1, 0.2] and len(alib.goals) == 4 * 9 * 2
    assert not alib.fingerprints & (lib.fingerprints | tlib.fingerprints)
    for (v, w), t in zip(alib.arcs, alib.templates):
        T = t.cycle_s + 9 * 0.2
        assert v == pytest.approx(0.06 / T) and w == pytest.approx(t.params.yaw_rad / T)
    d = alib.describe()
    assert d['family'] == 'arc' and [x['yaw_rad'] for x in d['levels']] == alib.yaws_rad
    f, b = alib.goal(LEFT, 3, 1), alib.goal(LEFT, 4, -1)          # backwards = reverse time
    assert b.start == f.end and b.end == f.start


def test_the_node_builds_every_committed_arc(cfg, scfg, monkeypatch):
    monkeypatch.setattr(cr, 'build_arc_template',
                        lambda designer, p: synthetic_arc_template(p.yaw_rad, p.stride_m))
    said = []
    lib = loc.build_arc_library(cfg, scfg, designer=object(), progress=said.append)
    assert lib.yaws_rad == [-0.2, -0.1, 0.1, 0.2] and len(said) == 4
    assert lib.lead_s == cfg.dispatch.phase_lead_s


def test_each_library_accepts_only_its_own_family(alib):
    with pytest.raises(loc.LocomotionError):
        loc.PhaseLibrary([synthetic_arc_template(0.1)], 0.2)
    with pytest.raises(loc.LocomotionError):
        loc.TurnLibrary([synthetic_arc_template(0.1)], 0.2)
    with pytest.raises(loc.LocomotionError):
        loc.ArcLibrary([tt.synthetic_turn_template(0.1)], 0.2)
    with pytest.raises(loc.LocomotionError):                          # the same arc twice
        loc.ArcLibrary([synthetic_arc_template(0.1), synthetic_arc_template(0.1, amp=0.5)], 0.2)


# ==================================================================== command mapping
ARCS = [(0.0018, -0.006), (0.0019, -0.003), (0.0022, 0.0037), (0.0021, 0.0072)]


def mapper(arcs=ARCS):
    return cmd.CommandMapper([0.001, 0.002], 0.0002, 1e-6, yaw_rates_rad_s=[0.005, 0.01],
                             yaw_deadband_rad_s=0.0005, arcs=arcs)


@pytest.mark.parametrize('v, w, direction, level', [
    (0.0022, 0.0037, cmd.FORWARD, 2), (0.0021, 0.0072, cmd.FORWARD, 3),
    (0.0018, -0.006, cmd.FORWARD, 0), (0.0019, -0.003, cmd.FORWARD, 1),
    (0.01, 0.1, cmd.FORWARD, 3), (0.01, 0.005, cmd.FORWARD, 2), (0.01, -0.1, cmd.FORWARD, 0),
    # backwards: the same arc in reverse, so both signs flip
    (-0.0022, -0.0037, cmd.REVERSE, 2), (-0.0021, -0.0072, cmd.REVERSE, 3),
    (-0.0018, 0.006, cmd.REVERSE, 0), (-0.0019, 0.003, cmd.REVERSE, 1)])
def test_a_combined_command_maps_to_an_arc(v, w, direction, level):
    intent, code = mapper().map((v, 0.0, 0.0), (0.0, 0.0, w))
    assert code is None
    assert intent == cmd.Intent(direction, level, abs(v), ARCS[level][0], cmd.ARC)
    # never faster than asked, in speed and in yaw rate
    assert ARCS[level][0] <= abs(v) and abs(ARCS[level][1]) <= abs(w)


@pytest.mark.parametrize('v, w', [(0.0015, 0.1), (0.01, 0.002), (0.0001, 0.1), (0.01, 0.0001)])
def test_a_combined_command_below_every_arc_means_stop(v, w):
    intent, code = mapper().map((v, 0.0, 0.0), (0.0, 0.0, w))
    assert code is None and not intent.moving and intent.granted_m_s == 0.0


def test_pure_commands_and_other_axes_are_unchanged_by_arcs():
    a, b = mapper(), mapper(None)
    for lin, ang in (((0.0015, 0, 0), (0, 0, 0)), ((-0.0025, 0, 0), (0, 0, 0)),
                     ((0, 0, 0), (0, 0, 0.012)), ((0, 0, 0), (0, 0, -0.007)),
                     ((0, 0, 0), (0, 0, 0)), ((0, 0.001, 0), (0, 0, 0.005)),
                     ((0.002, 0.001, 0), (0, 0, 0.005)), ((0, 0, 0), (0.1, 0, 0.005)),
                     ((float('nan'), 0, 0), (0, 0, 0.005))):
        assert a.map(lin, ang) == b.map(lin, ang)
    assert b.map((0.002, 0.0, 0.0), (0.0, 0.0, 0.005)) == (None, cmd.COMBINED)
    assert a.map((0.002, 0.0, 0.0), (0.1, 0.0, 0.005)) == (None, cmd.UNSUPPORTED_OTHER)


@pytest.mark.parametrize('arcs', [[], [(0.0, 0.01)], [(0.002, 0.0)], [(0.002, float('inf'))],
                                  [(0.002, 0.005)] * 2])
def test_bad_arcs_are_refused(arcs):
    with pytest.raises(ValueError):
        mapper(arcs)


@pytest.mark.parametrize('sign', [1, -1])
def test_the_nav2_adapters_arc_is_the_arc_the_node_walks(alib, lib, tlib, sign):
    """End to end: a Nav2 command near an arc's curvature selects exactly that arc."""
    a = ca.CmdAdapter(lib.speeds_m_s, tlib.speeds_m_s, arcs=alib.arcs)
    m = cmd.CommandMapper(lib.speeds_m_s, 0.0002, 1e-6, yaw_rates_rad_s=tlib.speeds_m_s,
                          yaw_deadband_rad_s=0.0005, arcs=alib.arcs)
    for level, (v, w) in enumerate(alib.arcs):
        for speed in (0.0011, v, 0.01):
            kind, lx, az = a.decide(sign * speed, sign * speed * (w / v) * 1.05)
            assert kind == ca.ARC
            intent, code = m.map((lx, 0.0, 0.0), (0.0, 0.0, az))
            assert code is None
            assert (intent.family, intent.level, intent.direction) == (cmd.ARC, level, sign)


def test_arcs_need_turning():
    with pytest.raises(ValueError):
        cmd.CommandMapper([0.001], 0.0002, 1e-6, arcs=ARCS)


# ==================================================================== config
def test_the_committed_steering_config(cfg, scfg):
    assert (scfg.stride_m, scfg.yaw_levels_rad, scfg.status) == (0.06, (0.1, 0.2), 'provisional')
    assert scfg.arcs == ((0.06, -0.2), (0.06, -0.1), (0.06, 0.1), (0.06, 0.2))
    d = scfg.to_dict()
    assert d['schema'] == loc.STEER_CONFIG_SCHEMA and len(d['sha256']) == 64


@pytest.mark.parametrize('change', [
    {'schema': 'x'}, {'status': 'accepted'}, {'yaw_levels_rad': []}, {'extra': 1},
    {'yaw_levels_rad': [0.2, 0.1]}, {'yaw_levels_rad': [-0.1, 0.1]},
    {'yaw_levels_rad': [0.1, 0.9]}, {'stride_m': 0.0}, {'stride_m': 0.061},
    {'stride_m': '0.06'}])
def test_the_steering_config_is_strict(cfg, change):
    with open(f'{fx.CONFIG_DIR}/{loc.STEER_CONFIG_FILE}') as f:
        data = yaml.safe_load(f)
    loc.parse_steer_config(dict(data), cfg)
    data.update(change)
    with pytest.raises(loc.LocomotionError):
        loc.parse_steer_config(data, cfg)


# ==================================================================== the session
def dispatch_world(cfg, lib, tlib, tcfg, alib, scfg, **kw):
    kw.setdefault('use_sim', True)
    every = types.SimpleNamespace(
        fingerprints=lib.fingerprints | tlib.fingerprints | alib.fingerprints,
        joint_names=lib.joint_names)
    plant = fk.FakeLocomotionTransport(every, lib.boundary_positions(0, 0), **kw)
    s = loc.LocomotionSession(cfg, lib, plant, turn_library=tlib, turn_config=tcfg,
                              arc_library=alib, steer_config=scfg)
    return fk.FakeWorld(s, plant), s, plant


@pytest.fixture
def world3(cfg, lib, tlib, tcfg, alib, scfg, gate_on):
    world, s, plant = dispatch_world(cfg, lib, tlib, tcfg, alib, scfg)
    tt.arm(world)
    return world, s, plant


def test_session_checks_its_steering_arguments(cfg, lib, tlib, tcfg, alib, scfg):
    tr = loc.ShadowTransport(lib.fingerprints | tlib.fingerprints | alib.fingerprints)
    turn = {'turn_library': tlib, 'turn_config': tcfg}
    for kw in ({**turn, 'arc_library': alib}, {**turn, 'steer_config': scfg},
               {'arc_library': alib, 'steer_config': scfg},                   # without turning
               {**turn, 'arc_library': tlib, 'steer_config': scfg}):
        with pytest.raises(loc.LocomotionError):
            loc.LocomotionSession(cfg, lib, tr, **kw)
    t = synthetic_arc_template(0.1)                                 # another neutral stance
    pts = copy.deepcopy(t.points)
    for p in (pts[0], pts[-1]):
        p['positions'] = [0.001] * len(p['positions'])
    other = loc.ArcLibrary([cr.CrawlTemplate(t.params, 1, t.joint_names, pts, t.report,
                                             t.boundaries, t.phase_info, t.boundary_body)], 0.2)
    with pytest.raises(loc.LocomotionError):
        loc.LocomotionSession(cfg, lib, tr, **turn, arc_library=other, steer_config=scfg)
    twin = loc.ArcLibrary([synthetic_arc_template(0.1, stride=0.06, amp=0.4)], 0.2)  # walk goals
    assert twin.fingerprints & lib.fingerprints
    with pytest.raises(loc.LocomotionError):
        loc.LocomotionSession(cfg, lib, tr, **turn, arc_library=twin, steer_config=scfg)


@pytest.mark.parametrize('level', range(4))
@pytest.mark.parametrize('direction', [1, -1])
def test_a_full_cycle_along_every_arc_each_way(world3, alib, level, direction):
    world, s, plant = world3
    v, w = alib.arcs[level]
    world.cmd = (direction * v, 0.0, direction * w)
    assert world.run_until(lambda: s.arc_cycles == direction, 120.0)
    assert (s.family, s.level, s.cycles, s.turn_cycles) == (cmd.ARC, level, 0, 0)
    assert all(g.fingerprint in alib.fingerprints and g.direction == direction
               for g in plant.goals)
    yaw = alib.yaws_rad[level]
    r = 0.06 / yaw
    x, y, a = s.planned_pose                               # base_link: +x right, +y front
    if direction > 0:
        assert (x, y, a) == pytest.approx((-r * (1 - math.cos(yaw)), r * math.sin(yaw), yaw))
        assert y > 0
    else:
        assert (x, y, a) == pytest.approx((-r * (1 - math.cos(yaw)), -r * math.sin(yaw), -yaw))
        assert y < 0
    world.cmd = (0.0, 0.0, 0.0)
    assert world.run_until(lambda: s.state == loc.READY, 30.0)
    st = s.status(world.wall)
    assert st['steering']['arc_cycles'] == direction and st['turning']['family'] == cmd.ARC
    assert [a['yaw_rad'] for a in st['steering']['arcs']] == alib.yaws_rad


def test_the_arc_changes_only_at_a_cycle_boundary(world3, alib, lib, tlib):
    """Left curve, then the right curve, straight on and a turn, each commanded mid-cycle."""
    world, s, plant = world3
    plan = [(alib.arcs[LEFT], cmd.ARC, LEFT), (alib.arcs[RIGHT_TIGHT], cmd.ARC, RIGHT_TIGHT),
            ((lib.speeds_m_s[1], 0.0), cmd.WALK, 1), ((0.0, tlib.speeds_m_s[0]), cmd.TURN, 0)]
    for (v, w), family, level in plan:
        world.cmd = (v, 0.0, w)
        assert world.run_until(lambda: (s.family, s.level) == (family, level) and s.b == 4, 200.0)
    world.cmd = (0.0, 0.0, 0.0)
    assert world.run_until(lambda: s.state == loc.READY, 30.0)
    assert (s.arc_cycles, s.cycles, s.turn_cycles) == (2, 1, 0)
    for a, b in zip(plant.goals, plant.goals[1:]):                  # one continuous chain
        assert b.start == a.end
        assert b.level == a.level or b.b_from == 0
    kinds = [e['event'] for e in s.log if e['event'] in ('family_change', 'level_change')]
    assert kinds == ['family_change', 'level_change', 'family_change', 'family_change']


def test_the_planned_pose_adds_up_over_the_families(world3, alib, lib):
    world, s, _ = world3
    world.cmd = (alib.arcs[LEFT_TIGHT][0], 0.0, alib.arcs[LEFT_TIGHT][1])
    assert world.run_until(lambda: s.arc_cycles == 1 and s.b == 0, 120.0)
    x, y, a = s.planned_pose
    world.cmd = (lib.speeds_m_s[1], 0.0, 0.0)
    assert world.run_until(lambda: s.cycles == 1 and s.b == 0, 120.0)
    # one 40 mm walking cycle straight on (+y of the body) from the turned pose
    dx, dy = lib.templates[1].boundary_body[-1][:2]
    c, sn = math.cos(a), math.sin(a)
    assert s.planned_pose == pytest.approx((x + c * dx - sn * dy, y + sn * dx + c * dy, 0.2))


def test_a_mid_arc_rest_re_arms_only_from_its_own_record(world3, alib):
    world, s, _ = world3
    world.cmd = (alib.arcs[RIGHT][0], 0.0, alib.arcs[RIGHT][1])
    assert world.run_until(lambda: s.b == 4, 60.0)
    world.cmd = (0.0, 0.0, 0.0)
    assert world.run_until(lambda: s.state == loc.READY, 30.0)
    ok, _ = world.request('disarm')
    assert ok and s.rest_family == cmd.ARC
    assert 'arc level 1' in tt.arm(world) and s.family == cmd.ARC and s.b == s.rest[1]
    ok, _ = world.request('home')
    assert ok and world.run_until(lambda: s.state == loc.READY and s.b == 0, 60.0)


def test_shadow_mode_records_arc_goals(cfg, lib, tlib, tcfg, alib, scfg):
    tr = loc.ShadowTransport(lib.fingerprints | tlib.fingerprints | alib.fingerprints)
    s = loc.LocomotionSession(cfg, lib, tr, turn_library=tlib, turn_config=tcfg,
                              arc_library=alib, steer_config=scfg)
    world = fk.FakeWorld(s, fk.StaticPlant(lib.boundary_positions(0, 0)))
    tt.arm(world)
    world.cmd = (alib.arcs[LEFT][0], 0.0, alib.arcs[LEFT][1])
    assert world.run_until(lambda: s.arc_cycles == 1, 120.0)
    assert tr.sent >= 9 and all(r['fingerprint'] in alib.fingerprints for r in tr.records)
    assert s.status(world.wall)['mode'] == 'shadow'


def test_with_turning_only_a_combined_command_is_still_rejected(cfg, lib, tlib, tcfg, gate_on):
    world, s, plant = tt.dispatch_world(cfg, lib, tlib, tcfg)
    tt.arm(world)
    world.cmd = (0.0022, 0.0, 0.0037)
    world.run(3.0)
    assert s.lease.rejections.get(cmd.COMBINED, 0) > 0 and not plant.goals
    assert 'steering' not in s.status(world.wall)


# ==================================================================== the node's opt-in
def test_the_node_flag_needs_turning(capsys):
    from spiderx_controller import m55_rclpy as m55r
    assert m55r.parse_args([]).steering is False
    assert m55r.parse_args(['--turning', '--steering']).steering is True
    with pytest.raises(SystemExit):
        m55r.parse_args(['--steering'])
    assert '--steering needs --turning' in capsys.readouterr().err
