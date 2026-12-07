from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    config = get_package_share_directory('robot_control') + '/config/robot_control.yaml'
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('control_source', default_value='trajectory',
                              choices=['path', 'trajectory', 'trajectory_only', 'velocity']),
        DeclareLaunchArgument('nav_cmd_vel_topic', default_value='/cmd_vel_nav'),
        DeclareLaunchArgument('cmd_vel_topic', default_value='/cmd_vel',
                              description='速度指令话题;接璇玑底盘时改为 /astrall/cmd_vel'),
        Node(
            package='robot_control',
            executable='control_node',
            name='robot_control',
            output='screen',
            parameters=[config, {'use_sim_time': LaunchConfiguration('use_sim_time'),
                                 'control.source': LaunchConfiguration('control_source'),
                                 'topics.nav_cmd_vel': LaunchConfiguration('nav_cmd_vel_topic'),
                                 'topics.cmd_vel': LaunchConfiguration('cmd_vel_topic')}],
        ),
    ])
