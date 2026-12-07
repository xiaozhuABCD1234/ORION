from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('host', default_value='127.0.0.1'),
        DeclareLaunchArgument('port', default_value='18091'),
        DeclareLaunchArgument('map_topic', default_value='/occupancy_map_2d/map'),
        DeclareLaunchArgument('teleop_topic', default_value='/teleop/cmd_vel'),
        DeclareLaunchArgument('map_frame', default_value='map'),
        DeclareLaunchArgument('base_frame', default_value='base_footprint'),
        DeclareLaunchArgument('chassis_enabled_topic', default_value='/astrall/enabled'),
        DeclareLaunchArgument('chassis_enable_service', default_value='/astrall/enable'),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        Node(
            package='nav_web',
            executable='nav_web',
            name='nav_web',
            output='screen',
            arguments=[
                '--host', LaunchConfiguration('host'),
                '--port', LaunchConfiguration('port'),
                '--map-topic', LaunchConfiguration('map_topic'),
                '--teleop-topic', LaunchConfiguration('teleop_topic'),
                '--map-frame', LaunchConfiguration('map_frame'),
                '--base-frame', LaunchConfiguration('base_frame'),
                '--chassis-enabled-topic', LaunchConfiguration('chassis_enabled_topic'),
                '--chassis-enable-service', LaunchConfiguration('chassis_enable_service'),
            ],
            parameters=[{'use_sim_time': LaunchConfiguration('use_sim_time')}],
        ),
    ])
