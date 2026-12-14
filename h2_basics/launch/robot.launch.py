"""Prawdziwy H2 EDU: tylko strażnik (+ robot_state_publisher). Kabel w port [12], laptop 192.168.123.99/24.

    cp $(ros2 pkg prefix h2_basics)/share/h2_basics/config/cyclonedds_h2.xml ~/cyclonedds_h2.xml  # raz
    # w ~/cyclonedds_h2.xml: NetworkInterface name = interfejs z adresem 192.168.123.99 (ip -br addr)
    export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
    export CYCLONEDDS_URI=file://$HOME/cyclonedds_h2.xml
    ros2 launch h2_basics robot.launch.py

Czuwak jest tu ZAWSZE włączony (deadman:=remote): ruch z kodu tylko, gdy operator trzyma R1 na pilocie.
Plan B, gdy R1 nie działa jako czuwak: ros2 launch h2_basics robot.launch.py deadman_button:=L1 (z instruktorem).
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    share = FindPackageShare('h2_basics')
    config = PathJoinSubstitution([share, 'config', 'h2_basics.yaml'])
    urdf = PathJoinSubstitution([share, 'urdf', 'H2.urdf'])
    return LaunchDescription([
        DeclareLaunchArgument('deadman_button', default_value='R1',
                              description='przycisk czuwaka na pilocie (plan B, gdy R1 nie działa: wybierz z instruktorem)'),
        Node(package='h2_basics', executable='h2_guard', name='h2_guard', output='screen', emulate_tty=True,
             parameters=[config, {'deadman': 'remote', 'deadman_button': LaunchConfiguration('deadman_button')}]),
        Node(package='robot_state_publisher', executable='robot_state_publisher', output='log',
             parameters=[{'robot_description': ParameterValue(Command(['cat ', urdf]), value_type=str)}]),
    ])
