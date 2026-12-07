"""Gravity-aligned Point-LIO with PCD localization and saved 2D/3D maps.

底盘执行链（璇玑 Astrall Hypertron 轮足机器狗）：
  local_planner_nav2(/cmd_vel_nav, TwistStamped) + 遥控(/cmd_vel)
    -> astrall_hardware/astrall_cmd_vel_mux -> astrall_bridge -> SDK AstrallMove
  只跑定位/规划时加 astrall_driver:=false。

说明：Astrall 是轮足四足机器狗，SDK 只提供机体系速度，不是四轮全向底盘；不再使用
ros2_control / omni_wheel_drive_controller。
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node

TRUE_WORDS = ('1', 'true', 'yes', 'on')


def _actions(context):
    def value(name):
        return context.launch_configurations[name]

    def flag(name):
        return value(name).strip().lower() in TRUE_WORDS

    directory = os.path.abspath(os.path.expanduser(value('map_dir')))
    files = {key: os.path.join(directory, value(key)) for key in ('pcd', 'map_yaml')}
    if value('octomap'):
        files['octomap'] = os.path.join(directory, value('octomap'))
    for filename in files.values():
        if not os.path.isfile(filename):
            raise RuntimeError('先验地图文件不存在: ' + filename)

    slam = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(
            get_package_share_directory('bringup'), 'launch', 'slam.launch.py')),
        launch_arguments={
            'gravity_align': 'true', 'occupancy_map_2d': 'false',
            'use_octomap': 'false', 'relocalization': 'false',
            'require_relocalization': 'true', 'wall_align': 'false',
            'use_driver': value('use_driver'),
            'backend': 'true', 'backend_save': 'false', 'pcd_save': 'false',
            'rviz': value('rviz'), 'console': value('console'),
            'foxglove': value('foxglove'),
            'foxglove_port': value('foxglove_port'),
            'rosbridge': value('rosbridge'),
            'planner': value('planner'),
            'controller_profile': 'astrall',
            # DWA 直接给速度仲裁节点发 TwistStamped；LocalTrajectory 仍发布给网页。
            'local_planner_publish_cmd_vel': 'true',
            'local_obstacle_mode': value('local_obstacle_mode'),
            'local_planner_cmd_vel_topic': '/cmd_vel_nav',
            'local_planner_odom_topic': '/aft_mapped_to_init',
            # 底盘由本文件接管（不重复起 robot_control）
            'robot_control': 'false',
        }.items(),
    )

    chassis = []
    if flag('astrall_driver'):
        chassis.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource(os.path.join(
                get_package_share_directory('astrall_hardware'), 'launch',
                'astrall_control.launch.py')),
            launch_arguments={
                'start_mux': 'true',
                'nav_cmd_vel_topic': '/cmd_vel_nav',
                'manual_cmd_vel_topic': '/cmd_vel',
                'estop_topic': '/estop',
                'use_sim_time': 'false',
                'astrall_retry': value('astrall_retry'),
            }.items(),
        ))

    nodes = [
        slam,
        *chassis,
        Node(package='relocalization', executable='relocalization_node',
             name='relocalization', output='screen', parameters=[
                 os.path.join(get_package_share_directory('relocalization'), 'config', 'mid360.yaml'),
                 {'map.path': files['pcd'], 'map.auto_start': True,
                  # 新先验 56 万点：加大精配准采样上限
                  'gicp.max_points': 60000}]),
        Node(package='nav2_map_server', executable='map_server',
             name='prior_map_server', output='screen', parameters=[{
                 'yaml_filename': files['map_yaml'], 'frame_id': 'map',
                 'topic_name': '/occupancy_map_2d/map', 'use_sim_time': False,
             }]),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='prior_map_lifecycle_manager', output='screen', parameters=[{
                 'autostart': True, 'node_names': ['prior_map_server'],
                 'bond_timeout': 10.0, 'use_sim_time': False,
             }]),
    ]
    if 'octomap' in files:
        nodes.append(Node(package='octomap_server', executable='octomap_server_node',
             name='octomap_server', output='screen', parameters=[{
                 'frame_id': 'map', 'base_frame_id': 'body',
                 'resolution': 0.2, 'octomap_path': files['octomap'],
                 'latch': True, 'use_sim_time': False,
             }], remappings=[('cloud_in', '/prior_map/disabled_cloud')]))
    return nodes


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('map_dir', default_value=os.path.join(os.getcwd(), 'PCD')),
        DeclareLaunchArgument('pcd', default_value='backend_map.pcd'),
        DeclareLaunchArgument('map_yaml', default_value='map_loops_cropped_1.yaml'),
        DeclareLaunchArgument('octomap', default_value='', description='可选的三维地图 .bt 文件'),
        DeclareLaunchArgument('use_driver', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='false'),
        DeclareLaunchArgument('console', default_value='true'),
        DeclareLaunchArgument('rosbridge', default_value='false'),
        DeclareLaunchArgument('foxglove', default_value='false'),
        DeclareLaunchArgument('foxglove_port', default_value='8765'),
        DeclareLaunchArgument('planner', default_value='true'),
        DeclareLaunchArgument('local_obstacle_mode', default_value='obstacle_grid',
                              choices=['obstacle_grid', 'esdf_clearance']),
        DeclareLaunchArgument(
            'astrall_driver', default_value='true',
            description='是否启动 Astrall 底盘驱动（速度仲裁 + SDK 桥；需带 ASTRALL_SDK_ZIP 构建）'),
        DeclareLaunchArgument(
            'astrall_retry', default_value='true',
            description='底盘未联网时 bridge 进程每 2 s 重启重试'),
        OpaqueFunction(function=_actions),
    ])
