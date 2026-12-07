#!/usr/bin/env python3
"""Self-contained closed-loop demo of nav2_mppi_planner/local_planner_nav2.

Starts:
  * scripts/demo_kinematic_sim.py: integrates /cmd_vel, broadcasts TF map -> base_footprint
    and publishes /odom (so the local controller gets velocity feedback and a pose without Gazebo)
  * scripts/demo_esdf_path_publisher.py: latched 3 m straight global path + a static local
    ESDF window around the robot (path corridor kept clear, obstacles beside the path)
  * the local planner itself (DWA controller + embedded nav2 costmap)

Verify in another terminal (use the same ROS_DOMAIN_ID if you isolate the demo):
  ros2 topic echo /cmd_vel geometry_msgs/msg/TwistStamped
  ros2 topic echo /planner/local_trajectory robot_control/msg/LocalTrajectory --once
  ros2 topic hz /cmd_vel

The demo intentionally does not launch robot_control: the planner already publishes
TwistStamped on /cmd_vel in this setup.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    share = get_package_share_directory('nav2_mppi_planner')
    use_sim_time = LaunchConfiguration('use_sim_time')
    local_obstacle_mode = LaunchConfiguration('local_obstacle_mode')

    simulator = Node(
        package='nav2_mppi_planner',
        executable='demo_kinematic_sim.py',
        name='mppi_demo_kinematic_sim',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time}],
    )

    feeder = Node(
        package='nav2_mppi_planner',
        executable='demo_esdf_path_publisher.py',
        name='mppi_demo_feeder',
        output='screen',
        parameters=[{'use_sim_time': use_sim_time, 'obstacle_mode': local_obstacle_mode}],
    )

    planner = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(share, 'launch', 'local_planner.launch.py')),
        launch_arguments={
            'use_sim_time': use_sim_time,
            'local_obstacle_mode': local_obstacle_mode,
        }.items(),
    )

    return LaunchDescription([
        DeclareLaunchArgument('use_sim_time', default_value='false'),
        DeclareLaunchArgument('local_obstacle_mode', default_value='esdf_clearance',
                              choices=['obstacle_grid', 'esdf_clearance']),
        simulator,
        feeder,
        planner,
    ])
