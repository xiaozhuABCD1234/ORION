"""启动 Mid-360 的 Point-LIO 后端。"""

import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def _clean_ld_library_path():
    """剔除 /opt/MVS：其旧 libusb 会导致后端加载 PCL 失败。"""
    raw = os.environ.get('LD_LIBRARY_PATH', '')
    paths = [p for p in raw.split(':') if p]
    kept = [p for p in paths if '/opt/MVS' not in p]
    if len(kept) == len(paths):
        return {}
    return {'LD_LIBRARY_PATH': ':'.join(kept) if kept
            else '/usr/lib/x86_64-linux-gnu:/lib/x86_64-linux-gnu'}


def generate_launch_description():
    params_arg = DeclareLaunchArgument(
        'params_file',
        default_value=PathJoinSubstitution([
            FindPackageShare('point_lio_backend'), 'config', 'backend_mid360.yaml'
        ]),
        description='后端参数 YAML')

    use_sim_time_arg = DeclareLaunchArgument(
        'use_sim_time', default_value='false')
    require_relocalization_arg = DeclareLaunchArgument('require_relocalization', default_value='false')

    gravity_align_arg = DeclareLaunchArgument('gravity_align', default_value='true')
    wall_align_arg = DeclareLaunchArgument('wall_align', default_value='')
    wall_align_wait_arg = DeclareLaunchArgument(
        'wall_align_wait_sec', default_value='', description='等待墙面对齐的最大雷达时长，留空使用 YAML')
    floor_filter_arg = DeclareLaunchArgument('floor_filter', default_value='')
    floor_filter_mode_arg = DeclareLaunchArgument(
        'floor_filter_mode', default_value='', description='multiview 或 local，留空使用 YAML')

    save_pcd_arg = DeclareLaunchArgument('save_pcd', default_value='')

    pcd_path_arg = DeclareLaunchArgument(
        'pcd_path', default_value='',
        description='后端 PCD 路径，留空使用 YAML 中的 output.pcd_path')

    def _backend_node(context):
        require_relocalization = LaunchConfiguration('require_relocalization').perform(context)
        params = [
            LaunchConfiguration('params_file').perform(context),
            {'use_sim_time': context.perform_substitution(
                LaunchConfiguration('use_sim_time')).strip().lower() in ('1', 'true', 'yes', 'on'),
             'relocalization.require_before_tf':
                 require_relocalization.strip().lower() in ('1', 'true', 'yes', 'on')}
        ]
        gravity_align = LaunchConfiguration('gravity_align').perform(context).strip().lower()
        wall_align = LaunchConfiguration('wall_align').perform(context).strip().lower()
        if wall_align:
            params.append({'wall_align.enabled': wall_align in ('1', 'true', 'yes', 'on')})
        wall_align_wait = LaunchConfiguration('wall_align_wait_sec').perform(context).strip()
        if wall_align_wait:
            params.append({'wall_align.wait_sec': float(wall_align_wait)})
        floor_filter = LaunchConfiguration('floor_filter').perform(context).strip().lower()
        if floor_filter:
            params.append({'floor_filter.enabled': floor_filter in ('1', 'true', 'yes', 'on')})
        floor_filter_mode = LaunchConfiguration('floor_filter_mode').perform(context).strip()
        if floor_filter_mode:
            params.append({'floor_filter.mode': floor_filter_mode})
        if gravity_align in ('0', 'false', 'no', 'off'):
            params.append({'graph.gravity_sigma_deg': 0.0, 'icp.lock_roll_pitch': False,
                           'floor_filter.enabled': False, 'wall_align.enabled': False})
        save_pcd = context.perform_substitution(LaunchConfiguration('save_pcd')).strip().lower()
        if save_pcd:
            params.append({'output.save_pcd': save_pcd in ('1', 'true', 'yes', 'on')})
        pcd_path = context.perform_substitution(LaunchConfiguration('pcd_path')).strip()
        if pcd_path:
            params.append({'output.pcd_path': pcd_path})
        return [Node(
            package='point_lio_backend',
            executable='point_lio_backend_node',
            name='point_lio_backend',
            output='screen',
            parameters=params,
            additional_env=_clean_ld_library_path(),
        )]

    return LaunchDescription([
        params_arg, use_sim_time_arg, gravity_align_arg, wall_align_arg, wall_align_wait_arg,
        require_relocalization_arg,
        floor_filter_arg, floor_filter_mode_arg, save_pcd_arg, pcd_path_arg,
        OpaqueFunction(function=_backend_node),
    ])
