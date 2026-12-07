"""MID-360 backpack navigation with Astrall or DEEP Robotics M20 chassis control.

Astrall 底盘执行链：
  local_planner_nav2(/cmd_vel_nav, TwistStamped) + 遥控(/cmd_vel)
    -> astrall_hardware/astrall_cmd_vel_mux -> astrall_bridge -> SDK AstrallMove
  （astrall_control.launch.py，需带 ASTRALL_SDK_ZIP 构建 astrall_hardware）

M20 使用同一速度仲裁，输出经 m20_hardware 转发到 /NAV_CMD 或 SDK 的 rl_deploy 接口。
本启动文件的定位/建图仍需要外接并标定的 MID-360；M20 内置传感器另有数据接口。
"""
import os
from ipaddress import IPv4Address
from math import isfinite
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from scipy.spatial.transform import Rotation


def share(package):
    return Path(get_package_share_directory(package))


def include(package, filename, **args):
    source = PythonLaunchDescriptionSource(str(share(package) / 'launch' / filename))
    return IncludeLaunchDescription(source, launch_arguments=args.items())


def sensor_tf(child, xyz, quat):
    flags = ['--x', '--y', '--z', '--qx', '--qy', '--qz', '--qw']
    args = [item for key, val in zip(flags, [*xyz, *quat]) for item in (key, str(val))]
    return Node(package='tf2_ros', executable='static_transform_publisher',
                name='body_to_' + child, arguments=args + ['--frame-id', 'body',
                                                            '--child-frame-id', child])


TRUE_WORDS = ('1', 'true', 'yes', 'on')


def _flag(context, name, default=False):
    raw = context.perform_substitution(LaunchConfiguration(name)).strip().lower()
    if not raw:
        return default
    return raw in TRUE_WORDS


def _value(context, name, default=''):
    return context.perform_substitution(LaunchConfiguration(name)).strip() or default


def chassis_actions(context):
    """Bring up at most one real chassis driver."""
    use_astrall = _flag(context, 'astrall_driver', True)
    use_m20 = _flag(context, 'm20_driver', False)
    if use_astrall and use_m20:
        raise RuntimeError('astrall_driver 与 m20_driver 不能同时启动')
    if use_m20:
        return [include(
            'm20_hardware', 'm20_control.launch.py',
            backend=LaunchConfiguration('m20_backend'),
            start_mux='true',
            nav_cmd_vel_topic='/cmd_vel_nav',
            manual_cmd_vel_topic='/cmd_vel',
            estop_topic='/estop',
            use_sim_time=LaunchConfiguration('use_sim_time'),
        )]
    if use_astrall:
        return [include(
            'astrall_hardware', 'astrall_control.launch.py',
            start_mux='true',
            nav_cmd_vel_topic='/cmd_vel_nav',
            manual_cmd_vel_topic='/cmd_vel',
            estop_topic='/estop',
            use_sim_time=LaunchConfiguration('use_sim_time'),
            astrall_retry=LaunchConfiguration('astrall_retry'),
        )]
    return []


def nodes(context):
    m20_driver = _flag(context, 'm20_driver', False)
    controller_profile = 'astrall'
    chassis_limits = {}
    if m20_driver:
        controller_profile = 'm20_sdk'
        if _value(context, 'm20_backend') == 'native':
            controller_profile = 'm20'
            config = share('m20_hardware') / 'config' / 'm20_native.yaml'
            limits = yaml.safe_load(config.read_text())['m20_native_bridge']['ros__parameters']
            chassis_limits = {
                'limits.max_linear_velocity': max(
                    limits['limits.max_forward'], limits['limits.max_reverse'],
                    limits['limits.max_side']),
                'limits.max_angular_velocity': limits['limits.max_yaw'],
            }
    else:
        # SW01's published all-terrain speed limit and AstrallMove command envelope.
        chassis_limits = {
            'limits.max_linear_velocity': 1.0,
            'limits.max_angular_velocity': 1.0,
        }
    chassis_default_enabled = '/m20/enabled' if m20_driver else '/astrall/enabled'
    chassis_default_service = '/m20/enable' if m20_driver else '/astrall/enable'
    profile = yaml.safe_load(Path(LaunchConfiguration('profile').perform(context)).read_text())
    xyz = profile['imu_xyz']
    rpy = profile['imu_rpy']
    footprint = list(map(float, profile['footprint_xy']))
    height = float(profile['height'])
    if (len(xyz) != 3 or len(rpy) != 3 or len(footprint) < 6 or len(footprint) % 2
            or not all(isfinite(v) for v in [*xyz, *rpy, *footprint, height]) or height <= 0):
        raise ValueError('请检查 profile 中的 imu_xyz、imu_rpy、footprint_xy 和 height')
    imu_to_base = Rotation.from_euler('xyz', rpy).inv()
    offset = -imu_to_base.apply(xyz)
    lio = yaml.safe_load((share('point_lio') / 'config/mid360.yaml').read_text())
    mapping = lio['/**']['ros__parameters']['mapping']
    rot = mapping['extrinsic_R']
    lidar_rotation = Rotation.from_matrix([rot[0:3], rot[3:6], rot[6:9]])
    sim_clock = LaunchConfiguration('use_sim_time')
    # 先验 2D 地图：给定 yaml 时用 map_server 发布，替代在线累积的占据栅格。
    prior_map_yaml = _value(context, 'prior_map_yaml')
    prior_map_actions = []
    if prior_map_yaml:
        if not os.path.isfile(prior_map_yaml):
            raise ValueError('先验 2D 地图不存在: ' + prior_map_yaml)
        prior_map_actions = [
            Node(package='nav2_map_server', executable='map_server', name='prior_map_server',
                 output='screen', parameters=[{'yaml_filename': prior_map_yaml,
                                               'frame_id': 'map',
                                               'topic_name': '/occupancy_map_2d/map',
                                               'use_sim_time': False}]),
            Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
                 name='prior_map_lifecycle_manager', output='screen',
                 parameters=[{'autostart': True, 'node_names': ['prior_map_server'],
                              'bond_timeout': 10.0, 'use_sim_time': False}]),
        ]
    robot_description = (share('robot_model') / 'urdf' / 'm20' / 'M20.urdf').read_text()
    robot_description_parameters = {
        'robot_description': robot_description,
        'use_sim_time': ParameterValue(sim_clock, value_type=bool),
    }
    return [
        Node(package='mid360_driver', executable='mid360_driver_node', name='mid360_driver',
             parameters=[str(share('mid360_driver') / 'config/param.yaml'),
                         {'host_ip': str(IPv4Address(profile['lidar_host_ip']))}],
             condition=IfCondition(LaunchConfiguration('use_driver'))),
        Node(package='robot_model', executable='robot_model_node', name='robot_model',
             parameters=[{'use_sim_time': ParameterValue(sim_clock, value_type=bool),
                          'description.publish': False,
                          'frames.offset_x': float(offset[0]), 'frames.offset_y': float(offset[1]),
                          'frames.offset_z': float(offset[2]),
                          'frames.offset_quaternion': imu_to_base.as_quat().tolist(),
                          'frames.lidar': ParameterValue('', value_type=str),
                          'footprint.points': footprint, 'footprint.height': height,
                          **chassis_limits}]),
        Node(package='robot_state_publisher', executable='robot_state_publisher',
             name='robot_state_publisher', output='screen',
             parameters=[robot_description_parameters]),
        Node(package='joint_state_publisher', executable='joint_state_publisher',
             name='joint_state_publisher', output='screen',
             condition=IfCondition(LaunchConfiguration('publish_default_joint_states')),
             parameters=[robot_description_parameters]),
        sensor_tf('imu_frame', [0, 0, 0], [0, 0, 0, 1]),
        sensor_tf('livox_frame', mapping['extrinsic_T'], lidar_rotation.as_quat()),
        include('bringup', 'slam.launch.py', use_driver='false', robot_model='false',
                robot_control='false', rviz='false', planner='true', use_octomap='false',
                controller_profile=controller_profile,
                # DWA 给速度仲裁节点发 TwistStamped；LocalTrajectory 仍发布给网页。
                local_planner_publish_cmd_vel='true',
                local_obstacle_mode=LaunchConfiguration('local_obstacle_mode'),
                local_planner_cmd_vel_topic='/cmd_vel_nav',
                local_planner_odom_topic='/aft_mapped_to_init',
                filter='true', relocalization=LaunchConfiguration('relocalization'),
                occupancy_map_2d='false' if prior_map_yaml else 'true',
                relocalization_params_file=LaunchConfiguration(
                    'relocalization_params_file'),
                require_relocalization=LaunchConfiguration('require_relocalization'),
                backend_save='false', pcd_save='false', use_sim_time=sim_clock,
                rosbridge=LaunchConfiguration('rosbridge'),
                foxglove=LaunchConfiguration('foxglove'),
                foxglove_port=LaunchConfiguration('foxglove_port'),
                console=LaunchConfiguration('console'),
                console_port=LaunchConfiguration('console_port'),
                chassis_enabled_topic=_value(
                    context, 'chassis_enabled_topic', chassis_default_enabled),
                chassis_enable_service=_value(
                    context, 'chassis_enable_service', chassis_default_service)),
        OpaqueFunction(function=chassis_actions),
        *prior_map_actions,
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('profile', description='实测安装配置 YAML 的完整路径'),
        DeclareLaunchArgument('use_driver', default_value='true'),
        DeclareLaunchArgument(
            'astrall_driver', default_value='true',
            description='是否启动 Astrall 底盘驱动（速度仲裁 + SDK 桥；需带 ASTRALL_SDK_ZIP 构建）'),
        DeclareLaunchArgument(
            'astrall_retry', default_value='true',
            description='底盘未联网时自动重试连接（bridge 进程重启）'),
        DeclareLaunchArgument(
            'm20_driver', default_value='false',
            description='启动 M20 速度桥（backend 选择厂商 rl_deploy 或 DrDDS 原生接口）'),
        DeclareLaunchArgument(
            'm20_backend', default_value='native', choices=['native', 'sdk'],
            description='M20 速度桥后端：sdk=厂商 rl_deploy 的 /rl_deploy/*；'
                        'native=/NAV_CMD + /MOTION_STATE（无需机器人侧部署）'),
        DeclareLaunchArgument('chassis_enabled_topic', default_value=''),
        DeclareLaunchArgument('chassis_enable_service', default_value=''),
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('publish_default_joint_states', default_value='true',
                              description='发布 M20 默认关节角用于模型显示；有真实 /joint_states 时设 false'),
        DeclareLaunchArgument('local_obstacle_mode', default_value='obstacle_grid',
                              choices=['obstacle_grid', 'esdf_clearance']),
        DeclareLaunchArgument('relocalization', default_value='false'),
        DeclareLaunchArgument(
            'prior_map_yaml', default_value='',
            description='先验 2D 占据图 yaml；设置后用它替代在线累积的 2D 栅格'),
        DeclareLaunchArgument(
            'relocalization_params_file', default_value='',
            description='先验图重定位参数 yaml（改好 map.path）；留空 = 包内默认 '
                        'PCD/backend_map.pcd'),
        DeclareLaunchArgument(
            'require_relocalization', default_value='false',
            description='未重定位成功前不发布导航用的 map->odom TF'),
        DeclareLaunchArgument('rosbridge', default_value='false'),
        DeclareLaunchArgument('foxglove', default_value='false'),
        DeclareLaunchArgument('foxglove_port', default_value='8765'),
        DeclareLaunchArgument('console', default_value='false'),
        DeclareLaunchArgument('console_port', default_value='18091'),
        OpaqueFunction(function=nodes),
    ])
