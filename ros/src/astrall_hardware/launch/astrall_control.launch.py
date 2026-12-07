"""璇玑 Astrall（Hypertron 轮足四足机器狗）底盘驱动。

链路：
    local_planner_nav2 (/cmd_vel_nav, TwistStamped)   遥控 (/cmd_vel, Twist)
                        └──────────┬───────────────────────────┘
                                   ▼
                    astrall_cmd_vel_mux（导航/遥控/急停/导航使能仲裁）
                                   ▼  Twist /astrall/cmd_vel
                          astrall_bridge（限幅/超时/心跳/使能/急停）
                                   ▼  SDK AstrallMove(vx, vy, vyaw)
                                  轮足机器狗

注意：Astrall 是轮足四足机器狗，不是四轮全向底盘；SDK 只提供机体系速度，没有轮关节。
本包不再使用 controller_manager / omni_wheel_drive_controller（旧的假四轮模型已删除）。

astrall_bridge 只在带厂商 SDK 构建时存在（-DASTRALL_SDK_ZIP=...）；缺二进制时本 launch
直接报错并给出重建命令，不会静默少起节点。
"""
import os
import shutil
from pathlib import Path

from ament_index_python.packages import get_package_prefix, get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

TRUE_WORDS = ('1', 'true', 'yes', 'on')


def _share():
    return Path(get_package_share_directory('astrall_hardware'))


def _flag(context, name, default=False):
    raw = context.perform_substitution(LaunchConfiguration(name)).strip().lower()
    if not raw:
        return default
    return raw in TRUE_WORDS


def _value(context, name, default=''):
    return context.perform_substitution(LaunchConfiguration(name)).strip() or default


def _actions(context):
    share = _share()
    bridge = Path(get_package_prefix('astrall_hardware')) / 'lib' / \
        'astrall_hardware' / 'astrall_bridge'
    if not os.access(bridge, os.X_OK):
        raise RuntimeError(
            'astrall_bridge 未构建（未链接厂商 SDK）。带 SDK 重建：\n'
            '  colcon build --packages-select astrall_hardware --cmake-args \\\n'
            '    -DASTRALL_SDK_ZIP="$HOME/下载/ASTRALL_SDK_1.1.1.zip"')

    use_sim_time = _flag(context, 'use_sim_time', False)
    actions = []

    if _flag(context, 'start_mux', True):
        actions.append(Node(
            package='astrall_hardware',
            executable='astrall_cmd_vel_mux',
            name='astrall_cmd_vel_mux',
            output='screen',
            parameters=[{
                'nav_topic': _value(context, 'nav_cmd_vel_topic', '/cmd_vel_nav'),
                'manual_topic': _value(context, 'manual_cmd_vel_topic', '/cmd_vel'),
                'estop_topic': _value(context, 'estop_topic', '/estop'),
                'navigation_mode_topic': _value(
                    context, 'navigation_mode_topic', '/nav_web/navigation_enabled'),
                'output_topic': _value(context, 'bridge_cmd_topic', '/astrall/cmd_vel'),
                'output_type': 'twist',
                'frame_id': 'base_footprint',
                'use_sim_time': use_sim_time,
            }],
        ))

    retry = _flag(context, 'astrall_retry', True)
    actions.append(Node(
        package='astrall_hardware',
        executable='astrall_bridge',
        name='astrall_bridge',
        output='screen',
        respawn=retry,
        respawn_delay=2.0,
        parameters=[_value(
            context, 'bridge_config', str(share / 'config' / 'astrall_bridge.yaml')),
            {'use_sim_time': use_sim_time}],
    ))
    return actions


def generate_launch_description():
    share = _share()
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument(
            'start_mux', default_value='true',
            description='是否起速度仲裁（导航/遥控/急停）。只跑桥接调试可设 false'),
        DeclareLaunchArgument(
            'nav_cmd_vel_topic', default_value='/cmd_vel_nav',
            description='MPPI 的 TwistStamped 导航速度输入'),
        DeclareLaunchArgument(
            'manual_cmd_vel_topic', default_value='/cmd_vel',
            description='遥控 Twist 输入（nav_web 在没有 robot_control 时直接发 /cmd_vel）'),
        DeclareLaunchArgument(
            'navigation_mode_topic', default_value='/nav_web/navigation_enabled',
            description='导航使能话题（建图模式下 nav_web 会发 false）'),
        DeclareLaunchArgument(
            'estop_topic', default_value='/estop'),
        DeclareLaunchArgument(
            'bridge_cmd_topic', default_value='/astrall/cmd_vel',
            description='仲裁输出到 SDK 桥的机体系 Twist 话题'),
        DeclareLaunchArgument(
            'astrall_retry', default_value='true',
            description='底盘未联网时自动重试连接（bridge 进程重启）'),
        DeclareLaunchArgument(
            'bridge_config', default_value=str(share / 'config' / 'astrall_bridge.yaml'),
            description='SDK 桥参数 yaml（限幅/超时/话题）'),
        OpaqueFunction(function=_actions),
    ])
