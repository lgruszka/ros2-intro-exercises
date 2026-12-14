"""Prawdziwy H2 EDU: tylko strażnik (+ robot_state_publisher). Kabel w port [12], laptop 192.168.123.99/24.

    export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
    export CYCLONEDDS_URI=file://$(ros2 pkg prefix h2_basics)/share/h2_basics/config/cyclonedds_h2.xml
    ros2 launch h2_basics robot.launch.py

Czuwak jest tu ZAWSZE włączony (deadman:=remote): ruch z kodu tylko, gdy operator trzyma R1 na pilocie.
"""
from launch import LaunchDescription
from launch.substitutions import Command, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    share = FindPackageShare('h2_basics')
    config = PathJoinSubstitution([share, 'config', 'h2_basics.yaml'])
    urdf = PathJoinSubstitution([share, 'urdf', 'H2.urdf'])
    return LaunchDescription([
        Node(package='h2_basics', executable='h2_guard', name='h2_guard', output='screen', emulate_tty=True,
             parameters=[config, {'deadman': 'remote'}]),
        Node(package='robot_state_publisher', executable='robot_state_publisher', output='log',
             parameters=[{'robot_description': ParameterValue(Command(['cat ', urdf]), value_type=str)}]),
    ])
