"""Makieta H2 + strażnik (bez robota): ros2 launch h2_basics mock.launch.py [fsm:=4] [deadman:=remote]

Czuwak w makiecie: ros2 service call /h2/mock/deadman std_srvs/srv/SetBool "{data: true}"
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    share = FindPackageShare('h2_basics')
    config = PathJoinSubstitution([share, 'config', 'h2_basics.yaml'])
    urdf = PathJoinSubstitution([share, 'urdf', 'H2.urdf'])
    return LaunchDescription([
        DeclareLaunchArgument('fsm', default_value='701', description='FSM makiety: 701 chód, 4 stanie (W14)'),
        DeclareLaunchArgument('deadman', default_value='remote', description='remote albo off'),
        DeclareLaunchArgument('rsp', default_value='true', description='robot_state_publisher z H2.urdf'),
        Node(package='h2_basics', executable='h2_mock', name='h2_mock', output='screen', emulate_tty=True,
             parameters=[config, {'fsm': LaunchConfiguration('fsm')}]),
        Node(package='h2_basics', executable='h2_guard', name='h2_guard', output='screen', emulate_tty=True,
             parameters=[config, {'deadman': LaunchConfiguration('deadman'), 'lowstate_timeout_s': 0.5}]),
        Node(package='robot_state_publisher', executable='robot_state_publisher', output='log',
             condition=IfCondition(LaunchConfiguration('rsp')),
             parameters=[{'robot_description': ParameterValue(Command(['cat ', urdf]), value_type=str)}]),
    ])
