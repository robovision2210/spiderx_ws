"""The validated crawl played offline through the servo bridge into VIRTUAL servos."""

import importlib.machinery
import importlib.util
import os

import pytest
from ament_index_python.packages import get_package_prefix
from spiderx_controller import m55_contract
from spiderx_controller import m55_crawl as cr
from spiderx_controller import m55_locomotion as loc

_path = os.path.join(get_package_prefix('spiderx_firmware'), 'lib', 'spiderx_firmware',
                     'servo_gait_report')
_loader = importlib.machinery.SourceFileLoader('servo_gait_report', _path)
report = importlib.util.module_from_spec(importlib.util.spec_from_loader(_loader.name, _loader))
_loader.exec_module(report)


@pytest.fixture(scope='module')
def crawl():
    """(joint rows, forward cycle, backward cycle, tolerance) of the fastest crawl level."""
    cfg = loc.load_config()
    template = cr.build_template(cr.load_designer(),
                                 cfg.crawl_params(cfg.gait.stride_levels_m[-1]))
    library = loc.PhaseLibrary([template], cfg.dispatch.phase_lead_s)
    joints = report.joint_rows(library.joint_names, *report.load_inputs())
    return (joints, report.sample_cycle(library, 0, 1), report.sample_cycle(library, 0, -1),
            cfg.dispatch.tracking_tolerance_rad)


def test_sampling_is_smooth_and_closes_the_cycle(crawl):
    _, forward, backward, _ = crawl
    for rows in (forward, backward):
        assert max(abs(a - b) for a, b in zip(rows[0], rows[-1])) < 1e-6
        # The design bound is 0.25 rad/s, so 0.0025 rad per 10 ms.
        assert max(abs(a - b) for p, q in zip(rows, rows[1:]) for a, b in zip(p, q)) < 0.0026
    assert len(forward) == len(backward)


def test_the_crawl_passes_the_bridge_untouched(crawl):
    joints, forward, backward, tolerance = crawl
    for rows in (forward, backward):
        r = report.replay(joints, rows, (0.05, 5.0, 0.0015))
        assert r['completed'], r['error']
        assert r['steps'] == len(rows)
        assert r['cut_at_limit'] == r['slowed'] == 0
        assert r['max_tracking_error_rad'] < tolerance


def test_a_servo_that_is_too_slow_is_noticed(crawl):
    joints, forward, _, tolerance = crawl
    assert report.replay(joints, forward, (0.30, 5.0, 0.0015))[
        'max_tracking_error_rad'] > tolerance


def test_a_posture_outside_the_limits_is_refused_before_it_moves(crawl):
    joints, forward, _, _ = crawl
    rows = [[v + 1.0 for v in r] for r in forward[:5]]
    r = report.replay(joints, rows, (0.05, 5.0, 0.0015))
    assert not r['completed'] and r['steps'] == 0 and 'direction_sign' in r['error']


def test_the_gate_is_still_closed():
    assert m55_contract.M55_LOCOMOTION_DISPATCH_ENABLED is False
