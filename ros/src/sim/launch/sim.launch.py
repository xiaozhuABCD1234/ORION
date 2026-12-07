import json
import os
import shutil
import subprocess
import tempfile
import xml.etree.ElementTree as ET
from xml.sax.saxutils import escape

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _float(context, name):
    return float(LaunchConfiguration(name).perform(context))


def _pattern_plugin(mount, csv, samples_per_second, rate, voxel_file):
    # 插件把点从 lidar_link 转到 base_link(mount 与 URDF 的 lidar_joint 同源),
    # 这样 ros_gz_bridge 直接转发,下游无需再做坐标变换。
    return ('  <plugin filename="gz-sim-mid360-pattern-system"'
            ' name="sim::Mid360Pattern">\n'
            '    <parent_link>lidar_link</parent_link>\n'
            '    <mount_x>{x}</mount_x>\n'
            '    <mount_y>{y}</mount_y>\n'
            '    <mount_z>{z}</mount_z>\n'
            '    <mount_roll>{roll}</mount_roll>\n'
            '    <mount_pitch>{pitch}</mount_pitch>\n'
            '    <mount_yaw>{yaw}</mount_yaw>\n'
            '    <csv_file>{csv}</csv_file>\n'
            '    <voxel_file>{voxels}</voxel_file>\n'
            '    <samples_per_second>{samples}</samples_per_second>\n'
            '    <update_rate>{rate}</update_rate>\n'
            '    <min_range>0.10</min_range>\n'
            '    <max_range>40.0</max_range>\n'
            '    <topic>/lidar</topic>\n'
            '    <frame_id>body</frame_id>\n'
            '  </plugin>\n').format(x=mount['x'], y=mount['y'], z=mount['z'],
                                   roll=mount['roll'], pitch=mount['pitch'],
                                   yaw=mount['yaw'], csv=escape(csv), voxels=escape(voxel_file),
                                   samples=int(samples_per_second), rate=rate)


def _generate_model(directory, mapping, mount, csv, samples_per_second, rate, voxel_file):
    source = os.path.join(get_package_share_directory('robot_model'), 'urdf',
                          'warehouse_agv', 'warehouse_agv.urdf')
    if not os.path.exists(source):
        raise RuntimeError('找不到 URDF:{}'.format(source))
    for tool in ('xacro', 'gz'):
        if shutil.which(tool) is None:
            raise RuntimeError(
                '缺少 {} 命令,无法生成仿真模型(需要 ROS 2 + Gazebo Harmonic)'.format(tool))
    urdf_path = os.path.join(directory, 'warehouse_agv.urdf')
    args = ['xacro', source, '-o', urdf_path]
    args += ['{}:={}'.format(k, v) for k, v in mapping.items()]
    subprocess.run(args, check=True, capture_output=True, text=True)
    sdf_text = subprocess.run(['gz', 'sdf', '-p', urdf_path], check=True,
                              capture_output=True, text=True).stdout
    sdf_text = sdf_text.replace('<sdf version="1.12"', '<sdf version="1.11"')
    sdf_text = sdf_text.replace("<sdf version='1.12'", "<sdf version='1.11'")
    marker = "<model name='warehouse_agv'>"
    if marker in sdf_text:
        sdf_text = sdf_text.replace(
            marker, marker + '\n' + _pattern_plugin(mount, csv, samples_per_second, rate, voxel_file), 1)
    target = os.path.join(directory, 'warehouse_agv')
    os.makedirs(target, exist_ok=True)
    with open(os.path.join(target, 'model.sdf'), 'w', encoding='utf-8') as stream:
        stream.write(sdf_text)
    with open(os.path.join(target, 'model.config'), 'w', encoding='utf-8') as stream:
        stream.write('<?xml version="1.0"?>\n<model>\n  <name>warehouse_agv</name>\n'
                     '  <version>1.0</version>\n  <sdf version="1.9">model.sdf</sdf>\n'
                     '</model>\n')
    return urdf_path


def _launch(context):
    share = get_package_share_directory('sim')
    world = LaunchConfiguration('world').perform(context)
    world_file = LaunchConfiguration('world_file').perform(context)
    if world_file:
        world_file = os.path.abspath(os.path.expanduser(world_file))
        if not os.path.isfile(world_file):
            raise RuntimeError(f'找不到 Gazebo 世界：{world_file}')
    else:
        world_file = os.path.join(share, 'world', f'{world}.sdf')
    world_element = ET.parse(world_file).getroot().find('world')
    world_name = world_element.get('name') if world_element is not None else None
    # Gazebo only publishes the global alias /clock when it owns that transport topic.
    clock_topic = f'/world/{world_name}/clock' if world_name else '/clock'
    voxel_file = os.path.splitext(world_file)[0] + '.voxels'
    if not os.path.isfile(voxel_file):
        voxel_file = ''
    # mount 只写进 URDF(插件按 ECM 位姿把点转到 base_link),桥接节点不再需要。
    mount = {
        'x': _float(context, 'mount_x'),
        'y': _float(context, 'mount_y'),
        'z': _float(context, 'mount_z'),
        'roll': _float(context, 'mount_roll'),
        'pitch': _float(context, 'mount_pitch'),
        'yaw': _float(context, 'mount_yaw'),
    }
    resource_dir = tempfile.mkdtemp(prefix='sim_models_')
    with open(os.path.join(share, 'config', 'gz_bridge.yaml'), encoding='utf-8') as stream:
        bridge_topics = stream.read()
    bridge_config = os.path.join(resource_dir, 'gz_bridge.yaml')
    with open(bridge_config, 'w', encoding='utf-8') as stream:
        stream.write('- ros_topic_name: /clock\n'
                     f'  gz_topic_name: {json.dumps(clock_topic)}\n'
                     '  ros_type_name: rosgraph_msgs/msg/Clock\n'
                     '  gz_type_name: gz.msgs.Clock\n'
                     '  direction: GZ_TO_ROS\n')
        stream.write(bridge_topics)
    mapping = {
        'lidar_x': mount['x'], 'lidar_y': mount['y'], 'lidar_z': mount['z'],
        'lidar_roll': mount['roll'], 'lidar_pitch': mount['pitch'],
        'lidar_yaw': mount['yaw'],
    }
    csv = os.path.expanduser(LaunchConfiguration('pattern_csv').perform(context))
    try:
        samples = max(1, int(LaunchConfiguration('pattern_samples').perform(context)))
    except ValueError as error:
        raise RuntimeError('pattern_samples 必须是正整数') from error
    try:
        rate = float(LaunchConfiguration('update_rate').perform(context))
    except ValueError as error:
        raise RuntimeError('update_rate 必须是数字') from error
    if not (rate > 0.0):
        raise RuntimeError('update_rate 必须大于 0')
    if csv and not os.path.isfile(csv):
        print('[sim] pattern csv 不存在:{}，改用内置 Mid360 扫描模式'.format(csv), flush=True)
        print('[sim]   内置模式覆盖 -7°~+52° 垂直视场，可直接运行。', flush=True)
    _generate_model(resource_dir, mapping, mount, csv, samples, rate, voxel_file)

    headless = LaunchConfiguration('headless').perform(context)
    gz_share = '/usr/share/gz'
    env = dict(os.environ)
    robot_model_share = get_package_share_directory('robot_model')
    env['GZ_SIM_SYSTEM_PLUGIN_PATH'] = '{}:{}'.format(
        os.path.join(share, '..', '..', 'lib'),
        env.get('GZ_SIM_SYSTEM_PLUGIN_PATH', ''))
    env['GZ_SIM_RESOURCE_PATH'] = ':'.join([
        resource_dir,
        os.path.dirname(world_file),
        os.path.join(share, 'models'),
        os.path.dirname(robot_model_share),
        os.path.join(gz_share, 'gz-sim8'),
        os.path.join(gz_share, 'gz-sim'),
    ]) + ':' + env.get('GZ_SIM_RESOURCE_PATH', '')

    args = ['gz', 'sim', '-r']
    if headless in ('true', '1'):
        args.append('-s')
    args.append(world_file)

    return [
        ExecuteProcess(cmd=args, output='screen', additional_env=env),
        Node(
            package='ros_gz_bridge',
            executable='parameter_bridge',
            name='gz_bridge',
            output='screen',
            parameters=[
                {
                    'use_sim_time': LaunchConfiguration('use_sim_time'),
                    'config_file': bridge_config,
                },
            ],
        ),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('world', default_value='room',
                              choices=['room', 'perimeter_road', 'pcd_layout'],
                              description='Gazebo 仿真场景'),
        DeclareLaunchArgument('world_file', default_value='',
                              description='自定义 SDF 路径，覆盖内置场景'),
        DeclareLaunchArgument('headless', default_value='false'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('mount_x', default_value='0.10'),
        DeclareLaunchArgument('mount_y', default_value='0.0'),
        DeclareLaunchArgument('mount_z', default_value='0.24'),
        DeclareLaunchArgument('mount_roll', default_value='0.0'),
        DeclareLaunchArgument(
            'mount_pitch', default_value='0.0',
            description='雷达相对底盘的俯仰安装角(rad),0.5236 = 前倾 30 度'),
        DeclareLaunchArgument('mount_yaw', default_value='0.0'),
        DeclareLaunchArgument(
            'pattern_csv', default_value='',
            description='外部 Mid360 扫描模式 CSV；留空则使用内置 -7°~+52° 非重复模式'),
        DeclareLaunchArgument('pattern_samples', default_value='100000'),
        DeclareLaunchArgument('update_rate', default_value='10.0'),
        OpaqueFunction(function=_launch),
    ])
