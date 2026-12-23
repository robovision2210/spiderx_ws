"""VIRTUAL servo bench: the SpiderX servo system and its controllers, without robot or simulator.

    ros2 launch spiderx_firmware servo_bench.launch.py

Everything runs under the namespace /servo_bench, so the virtual joint states never appear on
/joint_states, which carries only simulated or measured values
(docs/SPIDERX_SIMULATION_VS_HARDWARE.md, rule 3). No device is opened. The launch sends no motion
command: the virtual servos hold their start posture until someone sends a trajectory to
/servo_bench/leg_trajectory_controller.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

NAMESPACE = 'servo_bench'


def generate_launch_description():
    share = get_package_share_directory('spiderx_firmware')
    description = Command([
        'xacro ', os.path.join(share, 'urdf', 'spiderx_servo_bench.urdf.xacro'),
        ' servo_map:=', LaunchConfiguration('servo_map'),
        ' virtual_fail_after_s:=', LaunchConfiguration('virtual_fail_after_s')])
    return LaunchDescription([
        DeclareLaunchArgument(
            'servo_map', default_value=os.path.join(share, 'config', 'servo_map_virtual.yaml'),
            description='Servo calibration file. Only controller_type "virtual" can start.'),
        DeclareLaunchArgument(
            'virtual_fail_after_s', default_value='',
            description='Fault test: the virtual servos stop answering after this many seconds.'),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             namespace=NAMESPACE, output='screen',
             remappings=[('/tf', 'tf'), ('/tf_static', 'tf_static')],
             parameters=[{'robot_description': ParameterValue(description, value_type=str),
                          'use_sim_time': False}]),
        Node(package='controller_manager', executable='ros2_control_node', namespace=NAMESPACE,
             output='screen',
             remappings=[('~/robot_description', 'robot_description')],
             parameters=[os.path.join(share, 'config', 'servo_bench_controllers.yaml')]),
        # One spawner for both, in this order.
        Node(package='controller_manager', executable='spawner', namespace=NAMESPACE,
             output='screen',
             arguments=['joint_state_broadcaster', 'leg_trajectory_controller',
                        '--controller-manager', f'/{NAMESPACE}/controller_manager']),
    ])
