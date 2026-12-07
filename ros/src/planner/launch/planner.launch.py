"""全局规划 + 差速 DWA 局部控制启动文件。

局部控制使用差速 DWA 轨迹采样和局部代价图足迹检查；Astrall 通过 /cmd_vel_nav 接收速度。
"""
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare
from ament_index_python.packages import get_package_share_directory


def generate_launch_description():
    config = get_package_share_directory('planner') + '/config/planner.yaml'
    use_sim_time = LaunchConfiguration('use_sim_time')
    local_planner = LaunchConfiguration('local_planner')
    cmd_vel_topic = LaunchConfiguration('local_planner_cmd_vel_topic')
    publish_cmd_vel = LaunchConfiguration('local_planner_publish_cmd_vel')
    odom_topic = LaunchConfiguration('local_planner_odom_topic')

    def planner_node(context):
        profile = LaunchConfiguration('controller_profile').perform(context).strip().lower()
        parameters = [config, {'use_sim_time': use_sim_time}]
        if profile in ('m20', 'm20_sdk'):
            parameters.append(
                get_package_share_directory('planner') + '/config/planner_m20.yaml')
        return [Node(
            package='planner',
            executable='planner_node',
            name='planner',
            output='screen',
            parameters=parameters,
        )]

    local_dwa_controller = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(PathJoinSubstitution([
            FindPackageShare('nav2_mppi_planner'),
            'launch', 'local_planner.launch.py',
        ])),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'autostart': local_planner,
            'local_obstacle_mode': LaunchConfiguration('local_obstacle_mode'),
            'cmd_vel_topic': cmd_vel_topic,
            'publish_cmd_vel': publish_cmd_vel,
            'odom_topic': odom_topic,
            'controller_profile': LaunchConfiguration('controller_profile'),
        }.items(),
        condition=IfCondition(local_planner),
    )

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('controller_profile', default_value='default'),
        DeclareLaunchArgument('local_obstacle_mode', default_value='obstacle_grid',
                              choices=['obstacle_grid', 'esdf_clearance']),
        DeclareLaunchArgument('local_planner', default_value='true',
                              description='是否启动局部规划（输出 /planner/local_trajectory）'),
        DeclareLaunchArgument(
            'local_planner_cmd_vel_topic', default_value='/cmd_vel',
            description='nav2 局部规划 TwistStamped 输出话题（Astrall 驱动链用 /cmd_vel_nav）'),
        DeclareLaunchArgument(
            'local_planner_publish_cmd_vel', default_value='false',
            description='nav2 局部规划是否直接发布 TwistStamped；false 时只发 LocalTrajectory'),
        DeclareLaunchArgument(
            'local_planner_odom_topic', default_value='/odom',
            description='nav2 局部规划读取的里程计话题（真机为 /aft_mapped_to_init）'),
        OpaqueFunction(function=planner_node),
        local_dwa_controller,
    ])
