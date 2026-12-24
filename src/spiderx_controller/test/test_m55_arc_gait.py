"""M5.5 opt-in walking along curves (steering): the arc templates with the REAL geometry and mass
model - every committed arc passes the crawl's validation, starts and ends in the crawl's neutral
stance, walks forward and bends to its side.

Offline only: no ROS graph, no simulator.
"""

import concurrent.futures
import math
import multiprocessing

import m55_fixtures as fx
import pytest

from spiderx_controller import m55_crawl as cr
from spiderx_controller import m55_locomotion as loc


@pytest.fixture(scope='module')
def cfg():
    return fx.config()


@pytest.fixture(scope='module')
def scfg(cfg):
    return loc.load_steer_config(cfg, fx.CONFIG_DIR)


@pytest.fixture(scope='module')
def designer():
    return cr.load_designer()


def _build(arc):
    cfg = fx.config()
    return cr.build_arc_template(cr.load_designer(), loc.arc_params(cfg, *arc))


@pytest.fixture(scope='module')
def real_arcs(cfg, scfg):
    """The committed arcs, designed and validated with the node's function (~20 s each; two at a
    time, in processes of their own)."""
    spawn = multiprocessing.get_context('spawn')
    with concurrent.futures.ProcessPoolExecutor(2, mp_context=spawn) as pool:
        return loc.ArcLibrary(list(pool.map(_build, scfg.arcs)), cfg.dispatch.phase_lead_s)


def forward_left(designer, body):
    """The motion (forward, left) of the neutral foot-tip centroid for a body pose (x, y, yaw) in
    base_link's start frame (+x right, +y front)."""
    cx, cy = designer.tip_centroid()
    c, s = math.cos(body[2]), math.sin(body[2])
    x, y = body[0] + c * cx - s * cy, body[1] + s * cx + c * cy
    return y - cy, -(x - cx)


# ==================================================================== the arc templates
def test_every_committed_arc_validates_like_the_crawl(cfg, scfg, real_arcs):
    g = cfg.gait
    assert real_arcs.yaws_rad == [-0.2, -0.1, 0.1, 0.2]
    for t, (stride, yaw) in zip(real_arcs.templates, scfg.arcs):
        r = t.report
        assert r['schema'] == cr.ARC_SCHEMA and r['failures'] == []
        assert r['min_static_margin_m'] >= g.min_margin_m
        assert r['spline_min_static_margin_m'] >= g.min_margin_m
        assert r['max_joint_speed_rad_s'] <= g.max_joint_speed_rad_s
        assert r['max_spline_error_rad'] <= g.spline_tolerance_rad
        assert (r['stride_m'], r['yaw_rad']) == (stride, yaw)
        assert r['curvature_1_m'] == pytest.approx(yaw / 0.06)
        assert r['speed_m_s'] == pytest.approx(stride / r['cycle_s'])
        assert r['yaw_rate_rad_s'] == pytest.approx(yaw / r['cycle_s'])
        assert [list(x) for x in t.phase_info] == [list(x) for x in fx.PHASES]
        for i in t.boundaries:                            # every phase boundary is a rest point
            assert t.points[i]['velocities'] == [0.0] * len(t.joint_names)


def test_dispatched_arc_goals_respect_the_joint_speed_bound(cfg, real_arcs):
    for g in real_arcs.goals.values():
        v = max(abs(x) for p in g.points for x in p[2])
        assert v <= cfg.gait.max_joint_speed_rad_s + 1e-9


def test_arcs_start_and_end_in_the_crawls_neutral_stance(designer, real_arcs):
    names = designer.joint_order
    neutral = designer.joints({leg: designer.tips[leg] for leg in designer.tips},
                              {n: 0.0 for n in names})
    for t in real_arcs.templates:
        assert t.points[0]['positions'] == [neutral[n] for n in names]
        end = t.points[-1]['positions']
        assert max(abs(a - b) for a, b in zip(end, t.points[0]['positions'])) < 1e-9


def test_left_and_right_arcs_walk_forward_and_bend_their_way(designer, real_arcs):
    for t in real_arcs.templates:
        yaw = t.params.yaw_rad
        radius = 0.06 / abs(yaw)
        end = t.boundary_body[-1]
        fwd, left = forward_left(designer, end)
        assert end[2] == pytest.approx(yaw, abs=1e-12)
        assert fwd == pytest.approx(radius * math.sin(abs(yaw)), abs=1e-9) and fwd > 0
        assert left == pytest.approx(math.copysign(radius * (1 - math.cos(yaw)), yaw), abs=1e-9)


@pytest.mark.parametrize('yaw', [0.2, -0.2])
def test_feet_move_along_arcs_about_the_centre_beside_the_robot(cfg, designer, yaw):
    cyc = designer.design_arc(loc.arc_params(cfg, 0.06, yaw))
    cx, cy = designer.tip_centroid()
    assert cyc.center == pytest.approx((cx - 0.06 / yaw, cy))    # left of the robot = -x
    targets = cyc.foot_targets(cyc.cycle_s)
    for leg, tip in designer.tips.items():
        assert targets[leg] == pytest.approx(tip, abs=1e-12)
    ox, oy = cyc.center
    for ph in cyc.phases:
        if ph.kind != 'swing':
            continue
        r0 = math.hypot(ph.foot0[0] - ox, ph.foot0[1] - oy)
        for u in (0.25, 0.5, 0.75):
            _, feet, swing = cyc.state(ph.t0 + u * (ph.t1 - ph.t0))
            f = feet[ph.leg]
            assert swing == ph.leg and f[2] > ph.foot0[2]
            assert math.hypot(f[0] - ox, f[1] - oy) == pytest.approx(r0, abs=1e-12)


@pytest.mark.parametrize('stride, yaw', [
    (0.06, 0.0), (0.06, cr.MAX_TURN_YAW_RAD + 0.01), (0.06, float('nan')), (0.0, 0.1),
    (-0.06, 0.1), (0.06, True)])
def test_arc_params_are_checked(cfg, stride, yaw):
    p = loc.arc_params(cfg, 0.06, 0.1)
    with pytest.raises(cr.CrawlError):
        cr.ArcParams(**{**p.__dict__, 'stride_m': stride, 'yaw_rad': yaw}).check()
