"""SpiderX M7: odometry for the free-base walking bench in Gazebo Fortress (SIMULATION ONLY).

    ros2 launch spiderx_bringup fortress_m7_odometry.launch.py [evidence_dir:=DIR]

Includes the M5.5 walking bench (fortress_m55_walking.launch.py) with turning:=true and the
description's navigation:=true (the REP-103 frame base_footprint, imu_link and the simulated IMU),
and adds:
  * an IMU bridge: Gazebo /spiderx/imu (gz.msgs.IMU) -> ROS /imu/data (sensor_msgs/msg/Imu);
  * the leg odometry node (spiderx_controller m7_leg_odometry_node): /joint_states ->
    /spiderx/leg_odometry, no TF;
  * the robot_localization EKF (spiderx_localization config/ekf.yaml): leg odometry (vx, vy,
    vyaw) and the IMU yaw rate -> /odometry/filtered and TF odom -> dummy_link.

Gazebo ground truth (/spiderx/sim/world_poses) is never an odometry input; it stays the walking
bench's development monitor and an evaluation reference.

The locomotion node stays in SHADOW mode unless the build's dispatch gate is enabled (a local
enabling branch); this launch enables nothing. No hardware driver, no serial device.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, \
    SetLaunchConfiguration
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    bringup_share = get_package_share_directory('spiderx_bringup')
    localization_share = get_package_share_directory('spiderx_localization')

    walking = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(bringup_share, 'launch', 'fortress_m55_walking.launch.py')),
        launch_arguments={
            'rviz': LaunchConfiguration('rviz'),
            'headless': LaunchConfiguration('headless'),
            'evidence_dir': LaunchConfiguration('evidence_dir'),
            'steering': LaunchConfiguration('steering'),
            'turning': 'true',
        }.items(),
    )
    imu_bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        name='spiderx_imu_bridge',
        output='screen',
        arguments=['/spiderx/imu@sensor_msgs/msg/Imu[ignition.msgs.IMU'],
        remappings=[('/spiderx/imu', '/imu/data')],
        parameters=[{'use_sim_time': True}],
    )
    leg_odometry = Node(
        package='spiderx_controller',
        executable='m7_leg_odometry_node',
        name='spiderx_leg_odometry',
        output='screen',
        parameters=[{'use_sim_time': True}],
    )
    ekf = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node',
        output='screen',
        parameters=[os.path.join(localization_share, 'config', 'ekf.yaml'),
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
        # the description's M7 frames and IMU (spiderx_description launch/fortress.launch.py)
        SetLaunchConfiguration('navigation', 'true'),
        walking,
        imu_bridge,
        leg_odometry,
        ekf,
    ])
