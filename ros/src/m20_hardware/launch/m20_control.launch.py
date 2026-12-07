"""Bridge ORION's velocity arbitration to the DEEP Robotics M20.

Two mutually exclusive backends:

  sdk    - vendor sdk_deploy `rl_deploy` running on the robot with RemoteCommandType::kRos2;
           ORION publishes /rl_deploy/cmd_vel + /rl_deploy/command_state.
  native - robot's own DrDDS interfaces; ORION publishes /NAV_CMD (drdds/msg/NavCmd) and
           /MOTION_STATE (drdds/msg/MotionState). Requires navigation mode on the robot.
"""
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def _backend_is(name):
    return IfCondition(PythonExpression(
        ["'", LaunchConfiguration('backend'), "' == '", name, "'"]))


def generate_launch_description():
    share = get_package_share_directory('m20_hardware')
    config = share + '/config/m20_bridge.yaml'
    native_config = share + '/config/m20_native.yaml'
    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument(
            'backend', default_value='sdk',
            description='sdk: vendor rl_deploy (/rl_deploy/*); native: DrDDS /NAV_CMD'),
        DeclareLaunchArgument('start_mux', default_value='true'),
        DeclareLaunchArgument('nav_cmd_vel_topic', default_value='/cmd_vel_nav'),
        DeclareLaunchArgument('manual_cmd_vel_topic', default_value='/cmd_vel'),
        DeclareLaunchArgument('estop_topic', default_value='/estop'),
        DeclareLaunchArgument(
            'navigation_mode_topic', default_value='/nav_web/navigation_enabled'),
        DeclareLaunchArgument('bridge_config', default_value=config),
        DeclareLaunchArgument('native_config', default_value=native_config),
        Node(
            package='astrall_hardware',
            executable='astrall_cmd_vel_mux',
            name='m20_cmd_vel_mux',
            output='screen',
            condition=IfCondition(LaunchConfiguration('start_mux')),
            parameters=[{
                'nav_topic': LaunchConfiguration('nav_cmd_vel_topic'),
                'manual_topic': LaunchConfiguration('manual_cmd_vel_topic'),
                'estop_topic': LaunchConfiguration('estop_topic'),
                'navigation_mode_topic': LaunchConfiguration('navigation_mode_topic'),
                'output_topic': '/m20/cmd_vel',
                'output_type': 'twist',
                'frame_id': 'base_footprint',
                'use_sim_time': ParameterValue(
                    LaunchConfiguration('use_sim_time'), value_type=bool),
            }],
        ),
        Node(
            package='m20_hardware',
            executable='m20_bridge',
            name='m20_bridge',
            output='screen',
            condition=_backend_is('sdk'),
            parameters=[LaunchConfiguration('bridge_config'), {
                'use_sim_time': ParameterValue(
                    LaunchConfiguration('use_sim_time'), value_type=bool),
                'topics.estop': LaunchConfiguration('estop_topic'),
            }],
        ),
        Node(
            package='m20_hardware',
            executable='m20_native_bridge',
            name='m20_native_bridge',
            output='screen',
            condition=_backend_is('native'),
            parameters=[LaunchConfiguration('native_config'), {
                'use_sim_time': ParameterValue(
                    LaunchConfiguration('use_sim_time'), value_type=bool),
                'topics.estop': LaunchConfiguration('estop_topic'),
            }],
        ),
    ])
