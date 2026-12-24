"""SpiderX M8: SLAM Toolbox mapping on the M7 odometry bench (SIMULATION ONLY).

    ros2 launch spiderx_bringup fortress_m8_slam.launch.py [evidence_dir:=DIR]
    ros2 run nav2_map_server map_saver_cli -f <map>          # save the map

Includes fortress_m7_odometry.launch.py (walking bench with turning, navigation frames, IMU,
leg odometry, EKF) and adds slam_toolbox (spiderx_mapping config/slam_toolbox_sim.yaml): /scan +
TF odom -> base_footprint -> TF map -> odom and /map. Enables nothing.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    bringup_share = get_package_share_directory('spiderx_bringup')
    mapping_share = get_package_share_directory('spiderx_mapping')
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
    slam = Node(
        package='slam_toolbox',
        executable='sync_slam_toolbox_node',
        name='slam_toolbox',
        output='screen',
        parameters=[os.path.join(mapping_share, 'config', 'slam_toolbox_sim.yaml'),
                    {'use_sim_time': True}],
    )
    return LaunchDescription([
        DeclareLaunchArgument('rviz', default_value='false', description='true: also open RViz.'),
        DeclareLaunchArgument('headless', default_value='false',
                              description='true: Gazebo server only (EGL rendering).'),
        DeclareLaunchArgument('evidence_dir', default_value='',
                              description='the locomotion node writes its evidence here'),
        DeclareLaunchArgument('steering', default_value='false',
                              description='true: opt-in walking along curves (--steering)'),
        odometry,
        slam,
    ])
