from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def _default_params_file():
    return PathJoinSubstitution([FindPackageShare('costmap_2d'), 'config', 'mid360.yaml'])


def _nodes(context):
    params_file = LaunchConfiguration('costmap_2d_params_file').perform(context)
    parameters = [params_file, {
        'use_sim_time': ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool),
        'ground_topic': LaunchConfiguration('ground_topic').perform(context),
        'nonground_topic': LaunchConfiguration('nonground_topic').perform(context),
    }]
    radius = LaunchConfiguration('ground_radius').perform(context)
    sim_ground = LaunchConfiguration('sim_ground').perform(context).lower() in ('true', '1')
    # The simulated Mid-360 has sparse returns close to the ground under the robot.
    if not radius and sim_ground and params_file == _default_params_file().perform(context):
        radius = '4.0'
    if radius:
        parameters.append({'z.ground_radius': float(radius)})
    return [Node(package='costmap_2d', executable='costmap_2d_node',
                 name='costmap_2d', output='screen', parameters=parameters)]


def generate_launch_description():
    params_file = DeclareLaunchArgument(
        'costmap_2d_params_file', default_value=_default_params_file())
    use_sim_time = DeclareLaunchArgument('use_sim_time', default_value='false')
    return LaunchDescription([
        params_file, use_sim_time, DeclareLaunchArgument('ground_radius', default_value=''),
        DeclareLaunchArgument('ground_topic', default_value='/ground_segmentation/ground'),
        DeclareLaunchArgument('nonground_topic', default_value='/ground_segmentation/nonground'),
        DeclareLaunchArgument('sim_ground', default_value='false'),
        OpaqueFunction(function=_nodes),
    ])
