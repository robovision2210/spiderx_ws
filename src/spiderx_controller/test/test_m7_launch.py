"""M7/M8/M9 simulation launch files and their configs, read statically (no process is started).

Structure (what each launch includes and starts), the frames every consumer uses, that Gazebo
ground truth never feeds the EKF, that the Nav2 speeds stay within the locomotion levels, and that
the behaviour tree has no spin or back-up recovery. SIMULATION ONLY.
"""
import importlib.util
import math
import os
import xml.etree.ElementTree as ET

from ament_index_python.packages import get_package_share_directory
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, \
    SetLaunchConfiguration
from launch_ros.actions import Node
import yaml

# the frozen M5.5 walking levels and the opt-in turning rates (with lead-in), as published on
# /spiderx/locomotion/status (test_m55_gait / test_m55_turning pin the libraries themselves)
WALK = (0.0010638297872340426, 0.001895734597156398, 0.00234375)
TURN = (0.005025, 0.009346, 0.012876)
XACRO_NS = '{http://www.ros.org/wiki/xacro}'


def _share(pkg, *parts):
    return os.path.join(get_package_share_directory(pkg), *parts)


def _launch(name):
    path = _share('spiderx_bringup', 'launch', name)
    spec = importlib.util.spec_from_file_location(name.replace('.', '_'), path)
    mod = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(mod)
    return mod.generate_launch_description()


def _text(a):
    if isinstance(a, str):
        return a
    if isinstance(a, (list, tuple)):
        return ''.join(_text(x) for x in a)
    return getattr(a, 'text', None) or a.describe()


def _val(v):
    if isinstance(v, (bool, int, float, str)):
        return v
    if isinstance(v, (list, tuple)) and v and all(isinstance(x, (list, tuple)) for x in v):
        return [yaml.safe_load(_text(x)) for x in v]      # launch_ros yaml-dumps list items
    t = _text(v)
    return yaml.safe_load(t) if t.endswith('\n...\n') else t      # ... and plain strings


def _includes(ld):
    out = []
    for e in ld.entities:
        if isinstance(e, IncludeLaunchDescription):
            loc = _text(e.launch_description_source._LaunchDescriptionSource__location)
            out.append((os.path.basename(loc),
                        {_text(k): _text(v) for k, v in e.launch_arguments}))
    return out


def _nodes(ld):
    return {(n.node_package, n.node_executable): n for n in ld.entities if isinstance(n, Node)}


def _params(nd):
    files, values = [], {}
    for p in nd._Node__parameters:
        if hasattr(p, 'param_file'):
            files.append(os.path.basename(_text(p.param_file)))
        else:
            values.update({_text(k): _val(v) for k, v in p.items()})
    return files, values


def _remaps(nd):
    return [(_text(a), _text(b)) for a, b in nd._Node__remappings]


def _yaml(pkg, *parts):
    with open(_share(pkg, *parts)) as f:
        return yaml.safe_load(f)


def _args(ld):
    return {e.name: e.default_value for e in ld.entities if isinstance(e, DeclareLaunchArgument)}


def _steering_is_opt_in_and_passed_on(ld):
    assert _text(_args(ld)['steering']) == 'false'
    (_, args), = _includes(ld)
    assert args['steering'] == "LaunchConfig('steering')"


# ==================================================================== M7: odometry bench
def test_m7_includes_the_walking_bench_with_turning_and_the_navigation_frames():
    ld = _launch('fortress_m7_odometry.launch.py')
    assert set(_args(ld)) == {'rviz', 'headless', 'evidence_dir', 'steering'}
    kinds = [type(e).__name__ for e in ld.entities]
    sets = [e for e in ld.entities if isinstance(e, SetLaunchConfiguration)]
    assert len(sets) == 1 and _text(sets[0].name) == 'navigation' \
        and _text(sets[0].value) == 'true'
    # set before the include, so the description launch sees navigation:=true
    assert kinds.index('SetLaunchConfiguration') < kinds.index('IncludeLaunchDescription')
    (loc, args), = _includes(ld)
    assert loc == 'fortress_m55_walking.launch.py' and args['turning'] == 'true'
    _steering_is_opt_in_and_passed_on(ld)
    nodes = _nodes(ld)
    assert set(nodes) == {('ros_gz_bridge', 'parameter_bridge'),
                          ('spiderx_controller', 'm7_leg_odometry_node'),
                          ('robot_localization', 'ekf_node')}
    bridge = nodes[('ros_gz_bridge', 'parameter_bridge')]
    assert [_text(a) for a in bridge._Node__arguments] == \
        ['/spiderx/imu@sensor_msgs/msg/Imu[ignition.msgs.IMU']           # Gazebo -> ROS only
    assert _remaps(bridge) == [('/spiderx/imu', '/imu/data')]
    files, values = _params(nodes[('robot_localization', 'ekf_node')])
    assert files == ['ekf.yaml'] and values == {'use_sim_time': True}
    for nd in nodes.values():
        assert _params(nd)[1]['use_sim_time'] is True


def test_the_ekf_fuses_leg_odometry_and_imu_yaw_rate_only_never_ground_truth():
    p = _yaml('spiderx_localization', 'config', 'ekf.yaml')['ekf_filter_node']['ros__parameters']
    assert (p['world_frame'], p['odom_frame'], p['base_link_frame']) == \
        ('odom', 'odom', 'dummy_link')
    assert p['two_d_mode'] is True and p['publish_tf'] is True
    inputs = {k: v for k, v in p.items() if k[:-1] in ('odom', 'imu', 'pose', 'twist')}
    assert inputs == {'odom0': '/spiderx/leg_odometry', 'imu0': '/imu/data'}
    # x y z roll pitch yaw vx vy vz vroll vpitch vyaw ax ay az
    on = [i for i, b in enumerate(p['odom0_config']) if b]
    assert on == [6, 7, 11]                                           # vx, vy, vyaw
    assert [i for i, b in enumerate(p['imu0_config']) if b] == [11]  # vyaw
    with open(_share('spiderx_localization', 'config', 'ekf.yaml')) as f:
        assert 'world_poses' not in f.read()


# ==================================================================== M8: SLAM
def test_m8_adds_slam_toolbox_on_base_footprint():
    ld = _launch('fortress_m8_slam.launch.py')
    (loc, _), = _includes(ld)
    assert loc == 'fortress_m7_odometry.launch.py'
    _steering_is_opt_in_and_passed_on(ld)
    nodes = _nodes(ld)
    assert set(nodes) == {('slam_toolbox', 'sync_slam_toolbox_node')}
    files, values = _params(nodes[('slam_toolbox', 'sync_slam_toolbox_node')])
    assert files == ['slam_toolbox_sim.yaml'] and values == {'use_sim_time': True}
    p = _yaml('spiderx_mapping', 'config', 'slam_toolbox_sim.yaml')['slam_toolbox'][
        'ros__parameters']
    assert (p['map_frame'], p['odom_frame'], p['base_frame'], p['scan_topic'], p['mode']) == \
        ('map', 'odom', 'base_footprint', '/scan', 'mapping')


# ==================================================================== M9: Nav2
def test_m9_needs_a_map_and_starts_localization_navigation_and_the_adapter():
    ld = _launch('fortress_m9_navigation.launch.py')
    args = _args(ld)
    assert set(args) == {'map', 'rviz', 'headless', 'evidence_dir', 'steering'} and \
        args['map'] is None
    _steering_is_opt_in_and_passed_on(ld)
    (loc, _), = _includes(ld)
    assert loc == 'fortress_m7_odometry.launch.py'
    nodes = _nodes(ld)
    names = {nd._Node__node_name: key for key, nd in nodes.items()}
    lifecycle = [nd for nd in ld.entities if isinstance(nd, Node)
                 and nd.node_executable == 'lifecycle_manager']
    managed = {}
    for nd in lifecycle:
        _, values = _params(nd)
        assert values['autostart'] is True and values['use_sim_time'] is True
        managed[nd._Node__node_name] = values['node_names']
    assert managed == {'lifecycle_manager_localization': ['map_server', 'amcl'],
                       'lifecycle_manager_navigation': ['controller_server', 'planner_server',
                                                        'bt_navigator']}
    for name in ('map_server', 'amcl', 'controller_server', 'planner_server', 'bt_navigator',
                 'spiderx_nav_cmd_adapter'):
        assert name in names, name
    ctrl = nodes[('nav2_controller', 'controller_server')]
    assert _remaps(ctrl) == [('cmd_vel', '/cmd_vel_nav')]       # Nav2 never drives /cmd_vel
    _, values = _params(nodes[('nav2_bt_navigator', 'bt_navigator')])
    assert os.path.basename(values['default_nav_to_pose_bt_xml']) == 'spiderx_sim_navigate.xml'
    _, values = _params(nodes[('nav2_map_server', 'map_server')])
    assert values['yaml_filename'] == "LaunchConfig('map')"
    adapter = nodes[('spiderx_controller', 'm7_nav_cmd_adapter')]
    # wall clock (no use_sim_time); RPP rotates in place itself, so its arcs are walked
    assert _params(adapter) == ([], {'max_walk_curvature': 20.0}) and _remaps(adapter) == []


def test_every_navigation_consumer_uses_base_footprint_and_amcl_starts_at_its_pose():
    nav = _yaml('spiderx_navigation', 'config', 'nav2_sim.yaml')
    for section in ('bt_navigator', 'local_costmap', 'global_costmap'):
        p = nav[section]['ros__parameters'] if section == 'bt_navigator' else \
            nav[section][section]['ros__parameters']
        assert p['robot_base_frame'] == 'base_footprint', section
    assert nav['local_costmap']['local_costmap']['ros__parameters']['global_frame'] == 'odom'
    assert nav['global_costmap']['global_costmap']['ros__parameters']['global_frame'] == 'map'
    assert nav['controller_server']['ros__parameters']['odom_topic'] == '/odometry/filtered'
    amcl = _yaml('spiderx_localization', 'config', 'amcl_sim.yaml')['amcl']['ros__parameters']
    assert (amcl['base_frame_id'], amcl['odom_frame_id'], amcl['global_frame_id']) == \
        ('base_footprint', 'odom', 'map')
    # the description's base_footprint joint (navigation:=true): the map frame of the M8 run
    # starts at dummy_link's spawn pose, so AMCL starts where base_footprint was then
    root = ET.parse(_share('spiderx_description', 'urdf', 'spiderx.urdf.xacro')).getroot()
    joint, = [j for j in root.iter('joint') if j.get('name') == 'base_footprint_joint']
    xyz = [float(v) for v in joint.find('origin').get('xyz').split()]
    rpy = [float(v) for v in joint.find('origin').get('rpy').split()]
    assert joint.find('parent').get('link') == 'base_link'
    assert (rpy[0], rpy[1]) == (0.0, 0.0) and math.isclose(rpy[2], math.pi / 2)
    init = amcl['initial_pose']
    assert amcl['set_initial_pose'] is True
    assert math.isclose(init['x'], xyz[0]) and math.isclose(init['y'], xyz[1])
    assert math.isclose(init['yaw'], rpy[2])
    # opt-in: only inside <xacro:if value="$(arg navigation)">
    gated = [j for c in root.iter(XACRO_NS + 'if') for j in c.iter('joint')]
    assert joint in gated


def test_nav2_speeds_stay_within_the_locomotion_levels():
    p = _yaml('spiderx_navigation', 'config', 'nav2_sim.yaml')['controller_server'][
        'ros__parameters']
    rpp = p['FollowPath']
    assert rpp['plugin'].endswith('RegulatedPurePursuitController')
    assert math.isclose(rpp['desired_linear_vel'], max(WALK))
    assert min(WALK) < rpp['min_approach_linear_velocity'] < max(WALK)
    assert min(TURN) < rpp['rotate_to_heading_angular_vel'] <= max(TURN)
    assert rpp['allow_reversing'] is False and rpp['use_rotate_to_heading'] is True
    # the in-place rotation is not ramped from the measured yaw rate (a level chosen at random)
    assert rpp['max_angular_accel'] * (1.0 / p['controller_frequency']) >= max(TURN)
    # an arc below the rotation angle, down to the goal tolerance, stays a walk in the adapter
    tol = p['general_goal_checker']['xy_goal_tolerance']
    assert 2.0 * math.sin(rpp['rotate_to_heading_min_angle']) / tol < 20.0
    # a level change waits for a cycle boundary (about 20-26 s): progress is judged slowly
    assert p['progress_checker']['movement_time_allowance'] >= 120.0


def test_the_behaviour_tree_has_no_spin_back_up_or_wait():
    root = ET.parse(_share('spiderx_navigation', 'behavior_tree',
                           'spiderx_sim_navigate.xml')).getroot()
    tags = {e.tag for e in root.iter()}
    assert tags == {'root', 'BehaviorTree', 'RecoveryNode', 'PipelineSequence', 'RateController',
                    'ComputePathToPose', 'FollowPath', 'Sequence', 'ClearEntireCostmap'}
