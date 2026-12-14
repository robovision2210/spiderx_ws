"""M5.5 opt-in in-place turning: the turning templates (REAL geometry and mass model), the turn
library, the yaw command mapping, the session's gait families (synthetic libraries, the
dispatching fake and shadow mode), the config loader and the node's opt-in.

Offline only: no ROS graph, no simulator. Without turning, nothing may change: the default
mapping still rejects angular.z, and the frozen walking library digest is pinned in
test_m55_gait.py.
"""

import copy
import math
import types

import m55_fixtures as fx
import pytest
import yaml

from spiderx_controller import m55_command as cmd
from spiderx_controller import m55_contract as c55
from spiderx_controller import m55_crawl as cr
from spiderx_controller import m55_fake as fk
from spiderx_controller import m55_locomotion as loc


@pytest.fixture(scope='module')
def cfg():
    return fx.config()


@pytest.fixture(scope='module')
def tcfg(cfg):
    return loc.load_turn_config(cfg, fx.CONFIG_DIR)


@pytest.fixture(scope='module')
def designer():
    return cr.load_designer()


@pytest.fixture(scope='module')
def real_turn(cfg, designer):
    """The real 0.1 rad turning template (~15 s)."""
    return cr.build_turn_template(designer, loc.turn_params(cfg, 0.1))


@pytest.fixture
def gate_on(monkeypatch):
    monkeypatch.setattr(c55, 'M55_LOCOMOTION_DISPATCH_ENABLED', True)      # tests only


# ==================================================================== the turning template
def test_the_real_turn_template_validates_like_the_crawl(cfg, real_turn):
    r = real_turn.report
    g = cfg.gait
    assert r['schema'] == cr.TURN_SCHEMA and r['failures'] == []
    assert r['min_static_margin_m'] >= g.min_margin_m
    assert r['spline_min_static_margin_m'] >= g.min_margin_m
    assert r['max_joint_speed_rad_s'] <= g.max_joint_speed_rad_s
    assert r['max_spline_error_rad'] <= g.spline_tolerance_rad
    assert r['yaw_rad'] == 0.1 and r['yaw_rate_rad_s'] == pytest.approx(0.1 / r['cycle_s'])
    assert [k for k, _ in real_turn.phase_info] == [k for k, _ in fx.PHASES]
    assert [lg for _, lg in real_turn.phase_info] == [lg for _, lg in fx.PHASES]
    for i in real_turn.boundaries:                        # every phase boundary is a rest point
        assert real_turn.points[i]['velocities'] == [0.0] * len(real_turn.joint_names)
    assert real_turn.direction == 1


def test_the_turn_starts_and_ends_in_the_crawls_neutral_stance(designer, real_turn):
    names = designer.joint_order
    neutral = designer.joints({leg: designer.tips[leg] for leg in designer.tips},
                              {n: 0.0 for n in names})
    assert real_turn.points[0]['positions'] == [neutral[n] for n in names]
    end = real_turn.points[-1]['positions']
    assert max(abs(a - b) for a, b in zip(end, real_turn.points[0]['positions'])) < 1e-9


def test_the_turn_geometry(cfg, designer):
    p = loc.turn_params(cfg, 0.2)
    cyc = designer.design_turn(p)
    cx = sum(t[0] for t in designer.tips.values()) / 4
    cy = sum(t[1] for t in designer.tips.values()) / 4
    assert cyc.center == pytest.approx((cx, cy))
    shifts = [ph for ph in cyc.phases if ph.kind == 'shift']
    assert [ph.body1[2] for ph in shifts] == pytest.approx([0.05, 0.1, 0.15, 0.2, 0.2])
    # the end pose turns the body origin about the centre by the full yaw, with no sway
    end = shifts[-1].body1
    c, s = math.cos(0.2), math.sin(0.2)
    assert end[:2] == pytest.approx((cx - (c * cx - s * cy), cy - (s * cx + c * cy)), abs=1e-12)
    # at the end every foot is back at its neutral tip in the turned body frame
    targets = cyc.foot_targets(cyc.cycle_s)
    for leg, tip in designer.tips.items():
        assert targets[leg] == pytest.approx(tip, abs=1e-12)
    # each foot moves along an arc about the centre (constant radius), lifted only in its swing
    for ph in cyc.phases:
        if ph.kind != 'swing':
            continue
        f0 = ph.foot0
        r0 = math.hypot(f0[0] - cx, f0[1] - cy)
        for u in (0.25, 0.5, 0.75):
            _, feet, swing = cyc.state(ph.t0 + u * (ph.t1 - ph.t0))
            assert swing == ph.leg
            f = feet[ph.leg]
            assert math.hypot(f[0] - cx, f[1] - cy) == pytest.approx(r0, abs=1e-12)
            assert f[2] > f0[2]


def test_turn_params_are_checked(cfg):
    with pytest.raises(cr.CrawlError):
        loc.turn_params(cfg, cr.MAX_TURN_YAW_RAD + 0.01).check()
    with pytest.raises(cr.CrawlError):
        loc.turn_params(cfg, 0.0).check()
    with pytest.raises(cr.CrawlError):
        loc.turn_params(cfg, float('nan')).check()


def test_the_crawl_com_arithmetic_is_unchanged():
    """_com_xy on a 2-tuple body is the original crawl arithmetic, bit for bit."""
    body, c = (0.0123456789, -0.0456789), (0.051, -0.0576, 0.0717)
    assert cr._com_xy(body, c) == (body[0] + c[0], body[1] + c[1])
    assert cr._com_xy((*body, 0.0), c) == pytest.approx(cr._com_xy(body, c), abs=1e-15)


# ==================================================================== libraries
def synthetic_turn_template(yaw, amp=-0.3):
    """A synthetic counter-clockwise turn template: the fixture's shape with a different
    amplitude (so no goal equals a walking goal), TurnParams and (x, y, yaw) bodies."""
    t = fx.synthetic_template(0.02 * yaw / 0.1, amp=amp)
    params = cr.TurnParams(yaw, 0.012, 0.5, 0.6, 0.02, 0.015, 0.25, 0.9, 0.1, 0.02, 0.002)
    P = len(fx.PHASES)
    body = [(0.0, 0.0, yaw * k / P) for k in range(P + 1)]
    report = dict(t.report, schema=cr.TURN_SCHEMA, yaw_rate_rad_s=yaw / t.cycle_s)
    return cr.CrawlTemplate(params, 1, list(t.joint_names), t.points, report, t.boundaries,
                            list(t.phase_info), body)


def synthetic_turn_library(yaws=(0.1, 0.2, 0.3), lead_s=0.2):
    return loc.TurnLibrary([synthetic_turn_template(y) for y in yaws], lead_s)


@pytest.fixture(scope='module')
def lib():
    return fx.synthetic_library()


@pytest.fixture(scope='module')
def tlib():
    return synthetic_turn_library()


def test_the_turn_library(tlib, lib):
    assert len(tlib.goals) == 3 * 9 * 2
    assert not (tlib.fingerprints & lib.fingerprints)
    assert tlib.rates_rad_s == tlib.speeds_m_s
    assert all(b > a for a, b in zip(tlib.speeds_m_s, tlib.speeds_m_s[1:]))
    d = tlib.describe()
    assert d['family'] == 'turn' and [lv['yaw_rad'] for lv in d['levels']] == [0.1, 0.2, 0.3]
    # clockwise is the counter-clockwise phase reversed: same waypoints, opposite body yaw
    ccw, cw = tlib.goal(0, 3, 1), tlib.goal(0, 4, -1)
    assert ccw.phase == cw.phase == 3 and ccw.b_to == cw.b_from
    assert ccw.body_delta[2] == pytest.approx(-cw.body_delta[2]) and ccw.body_delta[2] > 0
    assert cw.start == ccw.end and cw.end == ccw.start


def test_each_library_accepts_only_its_own_family(lib):
    with pytest.raises(loc.LocomotionError):
        loc.PhaseLibrary([synthetic_turn_template(0.1)], 0.2)
    with pytest.raises(loc.LocomotionError):
        loc.TurnLibrary([fx.synthetic_template(0.02)], 0.2)


# ==================================================================== command mapping
def test_without_turning_angular_z_is_still_rejected():
    m = cmd.CommandMapper([0.001, 0.002], 0.0002, 1e-6)
    assert m.map((0.0, 0.0, 0.0), (0.0, 0.0, 0.01)) == (None, cmd.UNSUPPORTED_YAW)
    assert m.map((0.001, 0.0, 0.0), (0.0, 0.0, 0.01)) == (None, cmd.UNSUPPORTED_YAW)
    intent, code = m.map((0.0015, 0.0, 0.0), (0.0, 0.0, 0.0))
    assert code is None and intent == cmd.Intent(cmd.FORWARD, 0, 0.0015, 0.001)
    assert intent.family == cmd.WALK


def test_pure_yaw_maps_to_turning_levels():
    m = cmd.CommandMapper([0.001, 0.002], 0.0002, 1e-6, yaw_rates_rad_s=[0.005, 0.01],
                          yaw_deadband_rad_s=0.0005)
    intent, code = m.map((0.0, 0.0, 0.0), (0.0, 0.0, 0.012))
    assert code is None and intent == cmd.Intent(cmd.FORWARD, 1, 0.012, 0.01, cmd.TURN)
    intent, code = m.map((0.0, 0.0, 0.0), (0.0, 0.0, -0.007))
    assert code is None and intent == cmd.Intent(cmd.REVERSE, 0, 0.007, 0.005, cmd.TURN)
    assert m.map((0.0, 0.0, 0.0), (0.0, 0.0, 0.0001)) == (cmd.STOP, None)        # deadband
    intent, code = m.map((0.0, 0.0, 0.0), (0.0, 0.0, 0.002))                    # too slow
    assert code is None and not intent.moving and intent.requested_m_s == 0.002
    # walking is unchanged
    intent, code = m.map((-0.0025, 0.0, 0.0), (0.0, 0.0, 0.0))
    assert code is None and intent == cmd.Intent(cmd.REVERSE, 1, 0.0025, 0.002)


def test_combined_and_other_axes_are_rejected_with_turning():
    m = cmd.CommandMapper([0.001], 0.0002, 1e-6, yaw_rates_rad_s=[0.005],
                          yaw_deadband_rad_s=0.0005)
    assert m.map((0.001, 0.0, 0.0), (0.0, 0.0, 0.005)) == (None, cmd.COMBINED)
    assert m.map((0.0, 0.001, 0.0), (0.0, 0.0, 0.005)) == (None, cmd.UNSUPPORTED_LATERAL)
    assert m.map((0.0, 0.0, 0.0), (0.001, 0.0, 0.005)) == (None, cmd.UNSUPPORTED_OTHER)
    assert m.map((0.0, 0.0, 0.0), (0.0, 0.0, float('nan'))) == (None, cmd.NONFINITE)


@pytest.mark.parametrize('rates, deadband', [([], 0.0005), ([0.01, 0.005], 0.0005),
                                             ([0.005], 0.0), ([0.005], 0.006),
                                             ([0.005], 1e-7)])
def test_bad_yaw_levels_are_refused(rates, deadband):
    with pytest.raises(ValueError):
        cmd.CommandMapper([0.001], 0.0002, 1e-6, yaw_rates_rad_s=rates,
                          yaw_deadband_rad_s=deadband)


# ==================================================================== config
def test_the_committed_turning_config(cfg, tcfg):
    assert tcfg.yaw_levels_rad == (0.1, 0.2, 0.3) and tcfg.status == 'provisional'
    assert tcfg.yaw_deadband_rad_s == 0.0005 and len(tcfg.sha256) == 64
    d = tcfg.to_dict()
    assert d['schema'] == loc.TURN_CONFIG_SCHEMA and d['yaw_levels_rad'] == [0.1, 0.2, 0.3]


@pytest.mark.parametrize('change', [
    {'schema': 'x'}, {'status': 'accepted'}, {'yaw_levels_rad': []},
    {'yaw_levels_rad': [0.2, 0.1]}, {'yaw_levels_rad': [0.1, 0.9]},
    {'yaw_deadband_rad_s': 0.0}, {'yaw_deadband_rad_s': 1e-7}, {'extra': 1}])
def test_the_turning_config_is_strict(cfg, change):
    with open(f'{fx.CONFIG_DIR}/{loc.TURN_CONFIG_FILE}') as f:
        data = yaml.safe_load(f)
    data.update(change)
    with pytest.raises(loc.LocomotionError):
        loc.parse_turn_config(data, cfg)


# ==================================================================== the session
def both(lib, tlib):
    return types.SimpleNamespace(fingerprints=lib.fingerprints | tlib.fingerprints,
                                 joint_names=lib.joint_names)


def dispatch_world(cfg, lib, tlib, tcfg, **kw):
    kw.setdefault('use_sim', True)
    plant = fk.FakeLocomotionTransport(both(lib, tlib), lib.boundary_positions(0, 0), **kw)
    s = loc.LocomotionSession(cfg, lib, plant, turn_library=tlib, turn_config=tcfg)
    return fk.FakeWorld(s, plant), s, plant


def arm(world):
    world.run(1.0)
    ok, msg = world.request('arm')
    assert ok, msg
    return msg


def test_session_needs_both_turning_arguments(cfg, lib, tlib, tcfg):
    tr = loc.ShadowTransport(lib.fingerprints | tlib.fingerprints)
    with pytest.raises(loc.LocomotionError):
        loc.LocomotionSession(cfg, lib, tr, turn_library=tlib)
    with pytest.raises(loc.LocomotionError):
        loc.LocomotionSession(cfg, lib, tr, turn_config=tcfg)
    with pytest.raises(loc.LocomotionError):                     # walking library as turn
        loc.LocomotionSession(cfg, lib, tr, turn_library=lib, turn_config=tcfg)


def test_session_refuses_a_turn_library_with_another_neutral(cfg, lib, tcfg):
    t = synthetic_turn_template(0.1)
    pts = copy.deepcopy(t.points)
    for p in (pts[0], pts[-1]):
        p['positions'] = [0.001] * len(p['positions'])
    t = cr.CrawlTemplate(t.params, 1, t.joint_names, pts, t.report, t.boundaries, t.phase_info,
                         t.boundary_body)
    other = loc.TurnLibrary([t], 0.2)
    with pytest.raises(loc.LocomotionError):
        loc.LocomotionSession(cfg, lib, loc.ShadowTransport(other.fingerprints),
                              turn_library=other, turn_config=tcfg)


def test_a_full_turning_cycle_each_way(cfg, lib, tlib, tcfg, gate_on):
    for sign, direction in ((1, 1), (-1, -1)):
        world, s, plant = dispatch_world(cfg, lib, tlib, tcfg)
        arm(world)
        world.cmd = (0.0, 0.0, sign * tlib.speeds_m_s[1])
        assert world.run_until(lambda: s.turn_cycles == direction, 120.0)
        assert s.family == cmd.TURN and s.level == 1 and s.cycles == 0
        assert all(g.fingerprint in tlib.fingerprints for g in plant.goals)
        assert s.planned_yaw == pytest.approx(direction * 0.2)
        assert s.planned_xy == [0.0, 0.0]
        world.cmd = (0.0, 0.0, 0.0)
        assert world.run_until(lambda: s.state == loc.READY, 30.0)
        st = s.status(world.wall)
        assert st['turning']['turn_cycles'] == direction and st['intent']['family'] == cmd.WALK
        events = [e for e in s.log if e['event'] == 'goal_sent']
        assert events and all(e['family'] == cmd.TURN for e in events)


def test_family_change_mid_cycle_finishes_the_cycle_first(cfg, lib, tlib, tcfg, gate_on):
    world, s, plant = dispatch_world(cfg, lib, tlib, tcfg)
    arm(world)
    world.cmd = (lib.speeds_m_s[0], 0.0, 0.0)                       # walk forward
    assert world.run_until(lambda: s.b == 3, 60.0)
    world.cmd = (0.0, 0.0, -tlib.speeds_m_s[0])                     # now turn clockwise
    assert world.run_until(lambda: s.family == cmd.TURN, 60.0)
    walked = [g for g in plant.goals if g.fingerprint in lib.fingerprints]
    # the walking cycle was finished FORWARD (the direction in flight), never reversed
    assert [g.direction for g in walked] == [1] * 9 and s.cycles == 1
    assert any(e['event'] == 'family_change' for e in s.log)
    assert world.run_until(lambda: s.turn_cycles == -1, 120.0)
    turned = [g for g in plant.goals if g.fingerprint in tlib.fingerprints]
    assert turned and all(g.direction == -1 for g in turned)
    fk_goals = plant.goals
    for a, b in zip(fk_goals, fk_goals[1:]):                       # one continuous chain
        assert b.start == a.end


def test_from_rest_mid_cycle_the_fewest_phases_lead_to_the_other_family(
        cfg, lib, tlib, tcfg, gate_on):
    world, s, plant = dispatch_world(cfg, lib, tlib, tcfg)
    arm(world)
    world.cmd = (0.0, 0.0, tlib.speeds_m_s[0])                      # turn CCW
    assert world.run_until(lambda: s.b == 7, 60.0)
    world.cmd = (0.0, 0.0, 0.0)
    assert world.run_until(lambda: s.state == loc.READY, 30.0)
    assert s.family == cmd.TURN and s.b in (7, 8)
    b_rest = s.b
    n = len(plant.goals)
    world.cmd = (lib.speeds_m_s[0], 0.0, 0.0)                       # walk forward
    assert world.run_until(lambda: s.family == cmd.WALK and s.state == loc.WALKING, 60.0)
    finish = plant.goals[n:n + 9 - b_rest]
    assert all(g.fingerprint in tlib.fingerprints and g.direction == 1 for g in finish)


def test_a_mid_turn_rest_re_arms_only_from_its_own_record(cfg, lib, tlib, tcfg, gate_on):
    world, s, plant = dispatch_world(cfg, lib, tlib, tcfg)
    arm(world)
    world.cmd = (0.0, 0.0, tlib.speeds_m_s[2])
    assert world.run_until(lambda: s.b == 4, 60.0)
    world.cmd = (0.0, 0.0, 0.0)
    assert world.run_until(lambda: s.state == loc.READY, 30.0)
    ok, _ = world.request('disarm')
    assert ok and s.state == loc.DISARMED and s.rest_family == cmd.TURN
    msg = arm(world)
    assert 'turn level 2' in msg and s.family == cmd.TURN and s.b == s.rest[1]
    ok, _ = world.request('home')                                     # home within the family
    assert ok
    assert world.run_until(lambda: s.state == loc.READY and s.b == 0, 60.0)


def test_shadow_mode_records_turning_goals(cfg, lib, tlib, tcfg):
    tr = loc.ShadowTransport(lib.fingerprints | tlib.fingerprints)
    s = loc.LocomotionSession(cfg, lib, tr, turn_library=tlib, turn_config=tcfg)
    world = fk.FakeWorld(s, fk.StaticPlant(lib.boundary_positions(0, 0)))
    arm(world)
    world.cmd = (0.0, 0.0, tlib.speeds_m_s[0])
    assert world.run_until(lambda: s.turn_cycles == 1, 120.0)
    assert tr.sent >= 9 and all(r['fingerprint'] in tlib.fingerprints for r in tr.records)
    assert s.status(world.wall)['mode'] == 'shadow'


def test_without_turning_the_session_status_and_events_are_unchanged(cfg, lib, gate_on):
    plant = fk.FakeLocomotionTransport(lib, lib.boundary_positions(0, 0), use_sim=True)
    s = loc.LocomotionSession(cfg, lib, plant)
    world = fk.FakeWorld(s, plant)
    arm(world)
    world.cmd = (lib.speeds_m_s[0], 0.0, 0.0)
    assert world.run_until(lambda: s.phases_completed == 2, 30.0)
    world.cmd = (0.0, 0.0, 0.01)            # angular.z alone: rejected (the walk stops)
    world.run(3.0)
    assert s.lease.rejections.get(cmd.UNSUPPORTED_YAW, 0) > 0
    assert s.state != loc.WALKING and s.family == cmd.WALK and s.turn_cycles == 0
    st = s.status(world.wall)
    assert 'turning' not in st and 'family' not in st['intent']
    assert 'family' not in (st['goal'] or {})
    assert all('family' not in e for e in s.log)
    assert not any(e['event'] == 'family_change' for e in s.log)
