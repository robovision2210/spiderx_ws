"""SpiderX M9: Nav2 on the M7 odometry bench with AMCL on a saved map (SIMULATION ONLY).

    ros2 launch spiderx_bringup fortress_m9_navigation.launch.py map:=<map.yaml> \
        [evidence_dir:=DIR]

Includes fortress_m7_odometry.launch.py and adds:
  * map_server (the M8 map) and AMCL (spiderx_localization config/amcl_sim.yaml): map -> odom;
  * Nav2 controller_server (Regulated Pure Pursuit, publishes /cmd_vel_nav), planner_server
    (NavFn) and bt_navigator (spiderx_navigation behavior_tree/spiderx_sim_navigate.xml), with
    spiderx_navigation config/nav2_sim.yaml;
  * the command adapter (spiderx_controller m7_nav_cmd_adapter): /cmd_vel_nav -> /cmd_vel, pure
    walking or pure in-place turning at the locomotion node's levels, and with steering:=true
    also walking along the node's curves.

Nothing here arms the locomotion node or sends a goal: a run driver does both. Enables nothing.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

LOCALIZATION = ['map_server', 'amcl']
NAVIGATION = ['controller_server', 'planner_server', 'bt_navigator']


def generate_launch_description():
    bringup_share = get_package_share_directory('spiderx_bringup')
    amcl_cfg = os.path.join(get_package_share_directory('spiderx_localization'), 'config',
                            'amcl_sim.yaml')
    nav_share = get_package_share_directory('spiderx_navigation')
    nav_cfg = os.path.join(nav_share, 'config', 'nav2_sim.yaml')
    bt_xml = os.path.join(nav_share, 'behavior_tree', 'spiderx_sim_navigate.xml')
    sim = {'use_sim_time': True}
    odometry = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(bringup_share, 'launch', 'fortress_m7_odometry.launch.py')),
        launch_arguments={
            'rviz': LaunchConfiguration('rviz'),
            'headless': LaunchConfiguration('headless'),
            'evidence_dir': LaunchConfiguration('evidence_dir'),
            'steering': LaunchConfiguration('steering'),
        }.items(),
    )
    nodes = [
        Node(package='nav2_map_server', executable='map_server', name='map_server',
             output='screen',
             parameters=[amcl_cfg, sim, {'yaml_filename': LaunchConfiguration('map')}]),
        Node(package='nav2_amcl', executable='amcl', name='amcl', output='screen',
             parameters=[amcl_cfg, sim]),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_localization', output='screen',
             parameters=[sim, {'autostart': True, 'node_names': LOCALIZATION}]),
        Node(package='nav2_controller', executable='controller_server', name='controller_server',
             output='screen', parameters=[nav_cfg, sim],
             remappings=[('cmd_vel', '/cmd_vel_nav')]),
        Node(package='nav2_planner', executable='planner_server', name='planner_server',
             output='screen', parameters=[nav_cfg, sim]),
        Node(package='nav2_bt_navigator', executable='bt_navigator', name='bt_navigator',
             output='screen',
             parameters=[nav_cfg, sim, {'default_nav_to_pose_bt_xml': bt_xml,
                                        'default_nav_through_poses_bt_xml': bt_xml}]),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_navigation', output='screen',
             parameters=[sim, {'autostart': True, 'node_names': NAVIGATION}]),
        # wall clock (the locomotion lease is wall time). RPP rotates in place itself once the
        # carrot is more than rotate_to_heading_min_angle (0.35 rad) off; below that its curvature
        # (2 sin(a) / d) reaches 8.6 1/m at the 0.08 m goal tolerance, so any arc it sends is
        # walked straight rather than turned in place
        Node(package='spiderx_controller', executable='m7_nav_cmd_adapter',
             name='spiderx_nav_cmd_adapter', output='screen',
             parameters=[{'max_walk_curvature': 20.0}]),
    ]
    return LaunchDescription([
        DeclareLaunchArgument('map', description='absolute path of the M8 map (.yaml)'),
        DeclareLaunchArgument('rviz', default_value='false', description='true: also open RViz.'),
        DeclareLaunchArgument('headless', default_value='false',
                              description='true: Gazebo server only (EGL rendering).'),
        DeclareLaunchArgument('evidence_dir', default_value='',
                              description='the locomotion node writes its evidence here'),
        DeclareLaunchArgument('steering', default_value='false',
                              description='true: opt-in walking along curves (--steering)'),
        odometry,
    ] + nodes)
