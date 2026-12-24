"""Offline tests of the plan handling of scripts/m7/m7_run.py (no ROS, no simulator).

    PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest -q -p no:cacheprovider scripts/m7
"""
import argparse
import os
import sys

import pytest

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import m7_run as mr  # noqa: E402


def test_plans():
    assert mr.parse_plan('w3,t-3,w2') == (('walk', 1, 3), ('turn', -1, 3), ('walk', 1, 2))
    assert mr.parse_plan('l2, R1,l-1') == (('arc_left', 1, 2), ('arc_right_tight', 1, 1),
                                           ('arc_left', -1, 1))
    for bad in ('', 'w', 'w0', 'x2', 'w2,w1', 'l1,l-1', 'wl'):
        with pytest.raises(argparse.ArgumentTypeError):
            mr.parse_plan(bad)
    assert mr.validate_plan(mr.DRIVE_PLAN) == mr.DRIVE_PLAN


def test_the_arcs_of_each_kind():
    arcs = [{'stride_m': 0.06, 'yaw_rad': y, 'speed_m_s': v, 'rate_rad_s': w}
            for y, v, w in ((-0.2, 1.8, -6.0), (-0.1, 1.9, -3.0), (0.1, 2.2, 3.7), (0.2, 2.1, 7.2))]
    assert mr.arc_levels(arcs) == {
        'arc_left': (2.2, 3.7), 'arc_left_tight': (2.1, 7.2),
        'arc_right': (1.9, -3.0), 'arc_right_tight': (1.8, -6.0)}
    assert mr.arc_levels(arcs[2:3]) == {'arc_left': (2.2, 3.7), 'arc_left_tight': (2.2, 3.7)}


def test_arming_waits_until_the_node_sees_the_controller():
    ready = {'monitors': {'graph': {'action_server_present': True}, 'joint_states_age_s': 0.01,
                          'body_pose_age_s': 0.02}}
    assert mr.node_ready(ready)
    assert not mr.node_ready({}) and not mr.node_ready({'monitors': {'graph': None}})
    for key, value in (('graph', {'action_server_present': False}), ('graph', None),
                       ('joint_states_age_s', None), ('body_pose_age_s', None)):
        assert not mr.node_ready({'monitors': {**ready['monitors'], key: value}})
