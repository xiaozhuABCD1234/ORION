import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def _clean_ld_library_path():
    """剔除 /opt/MVS，避免其旧版 libusb 影响 PCL。"""
    raw = os.environ.get('LD_LIBRARY_PATH', '')
    paths = [p for p in raw.split(':') if p]
    kept = [p for p in paths if '/opt/MVS' not in p]
    if len(kept) == len(paths):
        return {}
    return {'LD_LIBRARY_PATH': ':'.join(kept) if kept
            else '/usr/lib/x86_64-linux-gnu:/lib/x86_64-linux-gnu'}


def _laser_mapping_node(context):
    laser_mapping_params = [
        PathJoinSubstitution([
            FindPackageShare('point_lio'),
            'config', 'mid360.yaml'
        ]).perform(context),
        {
            'mapping.gravity_align': ParameterValue(LaunchConfiguration('gravity_align'), value_type=bool),
            'use_imu_as_input': False,  # Change to True to use IMU as input of Point-LIO
            'prop_at_freq_of_imu': True,
            'check_satu': True,
            'init_map_size': 10,
            'point_filter_num': 3,  # Options: 1, 3
            'space_down_sample': True,
            'cube_side_length': 1000.0,  # Option: 1000
            'runtime_pos_log_enable': False,  # Option: True
        }
    ]

    raw = context.perform_substitution(LaunchConfiguration('pcd_save')).strip().lower()
    if raw:
        if raw not in ('true', 'false', '1', '0', 'yes', 'no', 'on', 'off'):
            raise RuntimeError(f"pcd_save 只接受 true/false,收到: {raw!r}")
        laser_mapping_params.append(
            {'pcd_save': {'pcd_save_en': raw in ('true', '1', 'yes', 'on')}})

    sim = context.perform_substitution(
        LaunchConfiguration('use_sim_time')).strip().lower()
    laser_mapping_params.append({'use_sim_time': sim in ('true', '1', 'yes', 'on')})

    return [Node(
        package='point_lio',
        executable='pointlio_mapping',
        name='laserMapping',
        output='screen',
        parameters=laser_mapping_params,
        additional_env=_clean_ld_library_path(),
    )]


def generate_launch_description():
    pcd_save_arg = DeclareLaunchArgument(
        'pcd_save', default_value='',
        description='正常退出时将前端点云写入 ./PCD/scans.pcd，留空使用 YAML 配置')

    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time', default_value='false')

    ld = LaunchDescription([
        DeclareLaunchArgument('gravity_align', default_value='true',
                              description='启动时使用 IMU 重力方向对齐世界坐标系 Z 轴'),
        pcd_save_arg,
        use_sim_time_arg,
        OpaqueFunction(function=_laser_mapping_node),
    ])

    return ld
