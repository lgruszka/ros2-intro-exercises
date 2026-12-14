"""H2 w symulacji MuJoCo (W15) + strażnik: ros2 launch h2_basics sim.launch.py sim_dir:=$(pwd)/sim [gantry:=true]

sim_dir = katalog z policy.onnx, sim_meta.json i scene/ (siatki: tools/get_meshes.sh). Czuwak jak w makiecie:
ros2 service call /h2/mock/deadman std_srvs/srv/SetBool "{data: true}"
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
        DeclareLaunchArgument('sim_dir', description='katalog z policy.onnx, sim_meta.json i scene/'),
        DeclareLaunchArgument('fsm', default_value='701', description='FSM na starcie: 701 chód, 4 stanie'),
        DeclareLaunchArgument('gantry', default_value='false', description='stojak: miednica trzymana w miejscu (W14 w fsm:=4)'),
        DeclareLaunchArgument('deadman', default_value='remote', description='remote albo off'),
        DeclareLaunchArgument('rsp', default_value='true', description='robot_state_publisher z H2.urdf'),
        Node(package='h2_basics', executable='h2_sim', name='h2_sim', output='screen', emulate_tty=True,
             parameters=[config, {'sim_dir': LaunchConfiguration('sim_dir'), 'fsm': LaunchConfiguration('fsm'),
                                  'gantry': LaunchConfiguration('gantry'), 'rate_hz': 200.0}]),
        Node(package='h2_basics', executable='h2_guard', name='h2_guard', output='screen', emulate_tty=True,
             parameters=[config, {'deadman': LaunchConfiguration('deadman'), 'lowstate_timeout_s': 0.5}]),
        Node(package='robot_state_publisher', executable='robot_state_publisher', output='log',
             condition=IfCondition(LaunchConfiguration('rsp')),
             parameters=[{'robot_description': ParameterValue(Command(['cat ', urdf]), value_type=str)}]),
    ])
