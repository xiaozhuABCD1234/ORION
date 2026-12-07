import os
import shutil
import subprocess
import tempfile

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


MOUNT_KEYS = ('x', 'y', 'z', 'roll', 'pitch', 'yaw')


def _urdf(mount, model):
    share = get_package_share_directory('robot_model')
    if model == 'm20':
        source = os.path.join(share, 'urdf', 'm20', 'M20.urdf')
        if not os.path.exists(source):
            return ''
        with open(source, 'r', encoding='utf-8') as stream:
            return stream.read()
    if model != 'warehouse_agv':
        raise RuntimeError('model 必须是 m20 或 warehouse_agv，收到 {!r}'.format(model))
    source = os.path.join(share, 'urdf', 'warehouse_agv', 'warehouse_agv.urdf')
    if not os.path.exists(source):
        return ''
    if shutil.which('xacro') is None:
        print('[robot_model] xacro 未安装,跳过 robot_state_publisher 的 URDF', flush=True)
        return ''
    with tempfile.TemporaryDirectory(prefix='robot_model_urdf_') as directory:
        target = os.path.join(directory, 'robot.urdf')
        args = ['xacro', source, '-o', target]
        args += ['lidar_{}:={}'.format(key, mount[key]) for key in MOUNT_KEYS]
        try:
            subprocess.run(args, check=True, capture_output=True, text=True)
        except subprocess.CalledProcessError as error:
            print('[robot_model] xacro 失败,回退到 robot_model 生成的描述: {}'.format(
                error.stderr.strip()), flush=True)
            return ''
        with open(target, 'r', encoding='utf-8') as stream:
            return stream.read()


def _nodes(context):
    config = os.path.join(get_package_share_directory('robot_model'), 'config', 'robot.yaml')
    model = LaunchConfiguration('model').perform(context).strip().lower()
    if model not in ('m20', 'warehouse_agv'):
        raise RuntimeError('model 必须是 m20 或 warehouse_agv，收到 {!r}'.format(model))
    publish_default_joint_states = LaunchConfiguration(
        'publish_default_joint_states').perform(context).strip().lower() in (
            'true', '1', 'yes', 'on')
    sim_time = LaunchConfiguration('use_sim_time').perform(context).strip().lower() in (
        'true', '1', 'yes', 'on')

    mount = {}
    for key in MOUNT_KEYS:
        value = LaunchConfiguration('mount_' + key).perform(context).strip()
        try:
            mount[key] = float(value) if value else None
        except ValueError as error:
            raise RuntimeError(
                'mount_{} 必须是数字,收到 {!r}'.format(key, value)) from error
    defaults = ({'x': 0.10, 'y': 0.0, 'z': 0.24, 'roll': 0.0, 'pitch': 0.0, 'yaw': 0.0}
                if model == 'warehouse_agv' else
                {'x': 0.0, 'y': 0.0, 'z': 0.58, 'roll': 0.0, 'pitch': 0.0, 'yaw': 0.0})
    for key in MOUNT_KEYS:
        if mount[key] is None:
            mount[key] = defaults[key]

    description = _urdf(mount, model)
    parameters = [config, {'use_sim_time': sim_time}]
    if model == 'warehouse_agv':
        parameters.append({
            'frames.offset_z': 0.0,
            'footprint.points': [0.17, -0.22, 0.17, 0.22, -0.33, 0.22, -0.33, -0.22],
            'footprint.padding': 0.02,
            'footprint.height': 0.19,
            'frames.lidar': '',
        })
    parameters.append({'frames.lidar_' + key: mount[key] for key in MOUNT_KEYS})

    actions = []
    if description:
        parameters.append({'description.publish': False})
        actions.append(Node(
            package='robot_state_publisher',
            executable='robot_state_publisher',
            name='robot_state_publisher',
            output='screen',
            parameters=[{'robot_description': description, 'use_sim_time': sim_time}],
        ))
        if model == 'm20' and publish_default_joint_states:
            actions.append(Node(
                package='joint_state_publisher',
                executable='joint_state_publisher',
                name='joint_state_publisher',
                output='screen',
                parameters=[{'robot_description': description, 'use_sim_time': sim_time}],
            ))
    actions.append(Node(
        package='robot_model',
        executable='robot_model_node',
        name='robot_model',
        output='screen',
        parameters=parameters,
    ))
    return actions


def generate_launch_description():
    args = [
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('model', default_value='m20',
                              description='默认 M20；可选 warehouse_agv'),
        DeclareLaunchArgument('publish_default_joint_states', default_value='true',
                              description='发布 M20 默认关节角；有真实 /joint_states 时设 false'),
    ]
    args += [DeclareLaunchArgument('mount_' + key, default_value='') for key in MOUNT_KEYS]
    return LaunchDescription(args + [OpaqueFunction(function=_nodes)])
