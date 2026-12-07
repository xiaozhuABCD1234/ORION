#!/usr/bin/env python3
"""Launch the differential-drive DWA local controller.

Expects the rest of the stack to provide:
  * TF map -> base_footprint
  * nav_msgs/Path              on topics.path   (default /planner/path, transient_local)
  * nav_msgs/OccupancyGrid on topics.obstacle_grid in obstacle_grid mode
  * In esdf_clearance mode:
  * sensor_msgs/Image 32FC1    on topics.esdf   (default /esdf/local/distance)
  * nav_msgs/MapMetaData       on topics.esdf_meta (default /esdf/local/meta)
  * optional nav_msgs/Odometry on topics.odom   (default /odom)

Outputs:
  * geometry_msgs/TwistStamped on topics.cmd_vel (default /cmd_vel)
  * robot_control/LocalTrajectory on topics.trajectory (default /planner/local_trajectory)
  * visualization_msgs/MarkerArray on topics.markers (default /planner/local_markers)

local_planner.yaml provides the local planner defaults. A chassis profile can override
these defaults. costmap.yaml configures the embedded "/local_costmap/local_costmap" node.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def launch_planner(context):
    share = get_package_share_directory('nav2_mppi_planner')
    config = os.path.join(share, 'config')
    params = [os.path.join(config, 'local_planner.yaml')]
    profile = LaunchConfiguration('controller_profile').perform(context)
    if profile != 'default':
        params.append(os.path.join(config, f'dwa_{profile}.yaml'))
    params.append(os.path.join(config, 'costmap.yaml'))
    if profile in ('m20', 'm20_sdk'):
        # M20's smaller footprint supports a tighter obstacle inflation band;
        # keep the shared/default and Astrall costmap settings unchanged.
        params.append(os.path.join(config, 'costmap_m20.yaml'))

    overrides = {
        'use_sim_time': LaunchConfiguration('use_sim_time'),
        'obstacle_mode': ParameterValue(
            LaunchConfiguration('local_obstacle_mode'), value_type=str),
        'topics.cmd_vel': ParameterValue(LaunchConfiguration('cmd_vel_topic'), value_type=str),
        'runtime.publish_cmd_vel': ParameterValue(
            LaunchConfiguration('publish_cmd_vel'), value_type=bool),
        'topics.odom': ParameterValue(LaunchConfiguration('odom_topic'), value_type=str),
    }
    return [Node(
        package='nav2_mppi_planner',
        executable='local_planner_nav2',
        name='local_planner_nav2',
        output='screen',
        emulate_tty=True,
        parameters=[*params, overrides],
    )]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('controller_profile', default_value='default',
                              choices=['default', 'astrall', 'm20', 'm20_sdk'],
                              description='DWA tuning profile for the chassis'),
        DeclareLaunchArgument('local_obstacle_mode', default_value='obstacle_grid',
                              choices=['obstacle_grid', 'esdf_clearance']),
        DeclareLaunchArgument(
            'use_sim_time', default_value='false',
            description='Use /clock (Gazebo/rosbag) instead of wall time'),
        DeclareLaunchArgument(
            'autostart', default_value='true',
            description='Start the local planner node'),
        DeclareLaunchArgument(
            'cmd_vel_topic', default_value='/cmd_vel',
            description='TwistStamped body velocity output topic'),
        DeclareLaunchArgument(
            'publish_cmd_vel', default_value='true',
            description='Publish TwistStamped directly (false = only LocalTrajectory)'),
        DeclareLaunchArgument(
            'odom_topic', default_value='/odom',
            description='Odometry topic used for the initial speed (real robot: /aft_mapped_to_init)'),
        OpaqueFunction(
            function=launch_planner, condition=IfCondition(LaunchConfiguration('autostart'))),
    ])
