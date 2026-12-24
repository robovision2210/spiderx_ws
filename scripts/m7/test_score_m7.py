"""Offline tests of scripts/m7/score_m7.py (synthetic runs; no ROS, no simulator).

    PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest -q -p no:cacheprovider scripts/m7
"""
import json
import math
import os
import sys

import pytest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import score_m7 as sc  # noqa: E402


def _close(a, b, tol=1e-9):
    return all(abs(x - y) <= tol for x, y in zip(a, b))


def test_pose_algebra():
    a, b = (0.3, -0.2, 0.7), (-0.1, 0.4, -2.0)
    assert _close(sc.compose(a, sc.inverse(a)), (0.0, 0.0, 0.0))
    assert _close(sc.compose(a, sc.relative(a, b)), b)
    assert sc.wrap(3 * math.pi) == pytest.approx(math.pi)


def _write(run, name, rows):
    with open(os.path.join(run, name), 'w') as f:
        for r in rows:
            f.write(json.dumps(r) + '\n')


def _synthetic_run(tmp_path, scale=1.0, mode='drive'):
    """Ground truth walks 0.3 m along world +y (body front) then turns 0.6 rad; the odometry
    reports the same motion from its own origin, scaled by `scale` in translation."""
    run = str(tmp_path)
    gt, odom, t = [], [], 0.0
    world_from_odom = (0.4, -0.3, 0.2)
    for k in range(301):                       # walk: 1 mm per 0.1 s
        t = 1.0 + 0.1 * k
        body = (0.0, 0.001 * k, 0.0)           # dummy_link in its start frame (+y = front)
        gt.append({'t': t, 'x': body[0], 'y': body[1], 'yaw': body[2]})
        o = sc.compose(sc.inverse(world_from_odom), (body[0] * scale, body[1] * scale, 0.0))
        odom.append({'t': t, 'x': o[0], 'y': o[1], 'yaw': o[2]})
    for k in range(1, 61):                     # turn in place about the foot-tip centroid
        t += 0.1
        fp0 = sc.compose((0.0, 0.3, 0.0), sc.FP_IN_BODY)
        fp = (fp0[0], fp0[1], fp0[2] + 0.01 * k)
        body = sc.compose(fp, sc.inverse(sc.FP_IN_BODY))
        gt.append({'t': t, 'x': body[0], 'y': body[1], 'yaw': body[2]})
        bo = sc.compose((0.0, 0.3 * scale, 0.0), sc.FP_IN_BODY)
        bo = sc.compose((bo[0], bo[1], bo[2] + 0.01 * k), sc.inverse(sc.FP_IN_BODY))
        o = sc.compose(sc.inverse(world_from_odom), bo)
        odom.append({'t': t, 'x': o[0], 'y': o[1], 'yaw': o[2]})
    _write(run, 'gt.jsonl', gt)
    _write(run, 'leg_odom.jsonl', odom)
    _write(run, 'ekf.jsonl', odom)
    _write(run, 'events.jsonl', [
        {'event': 'arm_response', 'gt': {'t': 1.0}},
        {'event': 'disarmed', 'gt': {'t': t}}])
    _write(run, 'status.jsonl', [
        {'sim_s': 1.0, 'cycles': 0, 'turn_cycles': 0},
        {'sim_s': 31.0, 'cycles': 1, 'turn_cycles': 0},
        {'sim_s': t, 'cycles': 1, 'turn_cycles': 1}])
    with open(os.path.join(run, 'summary.json'), 'w') as f:
        json.dump({'mode': mode, 'done': [0, 'complete']}, f)
    return run


def test_exact_odometry_has_no_drift_whatever_its_frame(tmp_path):
    out = sc.score(_synthetic_run(tmp_path))
    for name in ('leg_odometry', 'ekf'):
        d = out['drift'][name]
        assert d['available'] and d['max_position_error_m'] < 1e-9
        assert d['max_abs_yaw_error_rad'] < 1e-9
    m = out['ground_truth_motion']
    assert m['net_displacement_m'] == pytest.approx(0.3, abs=1e-9)
    assert m['abs_yaw_turned_rad'] == pytest.approx(0.6, abs=1e-9)


def test_a_scale_error_shows_as_drift_and_per_cycle(tmp_path):
    out = sc.score(_synthetic_run(tmp_path, scale=0.98))
    d = out['drift']['leg_odometry']
    assert d['final_position_error_m'] == pytest.approx(0.006, abs=1e-6)
    assert d['max_abs_yaw_error_rad'] < 1e-9
    walk, turn = out['cycles']
    assert walk['family'] == 'walk' and turn['family'] == 'turn'
    assert walk['gt']['forward_m'] == pytest.approx(0.3, abs=1e-9)
    assert walk['leg_odometry']['forward_m'] == pytest.approx(0.294, abs=1e-9)
    assert abs(walk['gt']['left_m']) < 1e-9
    assert turn['gt']['yaw_rad'] == pytest.approx(0.6, abs=1e-9)
    assert math.hypot(turn['gt']['forward_m'], turn['gt']['left_m']) < 1e-9  # in place


def test_arc_cycles_are_scored_against_the_plan(tmp_path):
    """A run with steering: the turning segment relabelled as an arc cycle, with planned poses."""
    run = _synthetic_run(tmp_path)
    walked = (0.0, 0.3, 0.0)
    fp0 = sc.compose(walked, sc.FP_IN_BODY)
    turned = sc.compose((fp0[0], fp0[1], fp0[2] + 0.6), sc.inverse(sc.FP_IN_BODY))
    rows = [{'sim_s': 1.0, 'cycles': 0, 'turn_cycles': 0, 'arc_cycles': 0,
             'planned_pose': [0.0, 0.0, 0.0]},
            {'sim_s': 31.0, 'cycles': 1, 'turn_cycles': 0, 'arc_cycles': 0,
             'planned_pose': list(walked)},
            {'sim_s': 37.0, 'cycles': 1, 'turn_cycles': 0, 'arc_cycles': -1,
             'planned_pose': list(turned)}]
    _write(run, 'status.jsonl', rows)
    walk, arc = sc.score(run)['cycles']
    assert (walk['family'], walk['direction']) == ('walk', 1)
    assert (arc['family'], arc['direction']) == ('arc', -1)
    for c in (walk, arc):
        for k in ('forward_m', 'left_m', 'yaw_rad'):
            assert c['planned'][k] == pytest.approx(c['gt'][k], abs=1e-9)


def test_world_surface_distance():
    assert sc.dist_to_world(0.0, 3.0) == pytest.approx(0.0)          # the north wall's face
    assert sc.dist_to_world(0.0, 2.9) == pytest.approx(0.1)
    assert sc.dist_to_world(-1.0, 1.4 + 0.25) == pytest.approx(0.05)  # pillar, r = 0.2
    assert sc.dist_to_world(-1.2, -1.6) == pytest.approx(0.2)         # inside box_b (0.8 x 0.4)


def test_map_cells_on_the_walls_score_zero(tmp_path):
    run = str(tmp_path)
    res, w, h = 0.05, 140, 140                  # origin -3.5, -3.5: covers the room
    pix = bytearray([205]) * (w * h)            # unknown
    for col in range(w):
        x = -3.5 + (col + 0.5) * res
        if -2.9 < x < 2.9:
            row = h - int(round((3.025 + 3.5) / res - 0.5)) - 1     # the cell centred at y 3.025
            pix[row * w + col] = 0              # occupied
    with open(os.path.join(run, 'map.pgm'), 'wb') as f:
        f.write(b'P5\n# test\n%d %d\n255\n' % (w, h) + bytes(pix))
    with open(os.path.join(run, 'map.yaml'), 'w') as f:
        f.write('image: map.pgm\nresolution: 0.05\norigin: [-3.5, -3.5, 0]\nnegate: 0\n'
                'occupied_thresh: 0.65\nfree_thresh: 0.25\n')
    out = sc.map_score(run, (0.0, 0.0, 0.0))
    assert out['cells']['occupied'] == sum(1 for c in range(w)
                                           if -2.9 < -3.5 + (c + 0.5) * res < 2.9)
    assert out['occupied_to_world_surface_m']['max'] <= 0.026
    assert out['occupied_to_world_surface_m']['within_one_cell'] == 1.0
    shifted = sc.map_score(run, (0.0, -0.2, 0.0))          # a wrong alignment shows
    assert shifted['occupied_to_world_surface_m']['median'] > 0.15


def test_the_gzipped_evidence_scores_the_same(tmp_path):
    import gzip
    run = _synthetic_run(tmp_path, scale=0.98)
    plain = sc.score(run)
    for name in ('gt', 'leg_odom', 'ekf', 'status'):
        path = os.path.join(run, name + '.jsonl')
        with open(path, 'rb') as f, gzip.open(path + '.gz', 'wb') as g:
            g.write(f.read())
        os.remove(path)
    packed = sc.score(run)
    assert packed['drift'] == plain['drift'] and packed['cycles'] == plain['cycles']


def test_path_tracks_follow_the_cycles(tmp_path):
    """plot_path.tracks: one walked and one planned pose per cycle boundary, plus the start."""
    import plot_path as pp
    run = str(tmp_path)
    _write(run, 'gt.jsonl', [{'t': 0.1 * k, 'x': 0.0, 'y': 1e-3 * k, 'yaw': 0.0}
                             for k in range(121)])
    _write(run, 'status.jsonl', [
        {'sim_s': 0.1 * k, 'boundary': 0, 'cycles': k // 60, 'turn_cycles': 0, 'arc_cycles': 0,
         'family': 'walk', 'direction': 1, 'planned_pose': [0.0, 0.06 * (k // 60), 0.0]}
        for k in range(10, 121, 2)])
    _write(run, 'events.jsonl', [{'event': 'start', 'goals': [[0.05, 0.2, 0.0]], 'gt': None},
                                 {'event': 'arm_response', 'gt': {'t': 1.0}},
                                 {'event': 'disarmed', 'gt': {'t': 12.0}}])
    w0, sway, walked, planned, goals = pp.tracks(run)
    assert _close(walked[0], w0) and goals == [[0.05, 0.2, 0.0]] and sway
    assert len(walked) == len(planned) == 3
    assert _close([q[1] - w0[1] for q in planned], (0.0, 0.06, 0.12))
    assert _close([q[1] - w0[1] for q in walked], (0.0, 0.05, 0.11), tol=0.0021)
