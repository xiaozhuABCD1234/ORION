#!/usr/bin/env python3
"""Toy kinematic simulator for local_planner_demo.launch.py.

Integrates the planner's geometry_msgs/TwistStamped /cmd_vel as an idealised omni base and
publishes:
  * TF map -> base_footprint (dynamic, 50 Hz)
  * nav_msgs/Odometry on /odom         (10 Hz, twist in the base frame)

This closes the MPPI loop in the demo (velocity feedback via /odom, pose feedback via TF)
without Gazebo or ros2_control, so the recorded /cmd_vel accelerates, cruises and stops at
the goal like on the real robot. The model is a pure point integrator: the demo does not
simulate collisions (the synthetic ESDF already keeps the planner away from obstacles).

Demo helper only - not used by the production launch file.
"""

import math

import rclpy
from geometry_msgs.msg import TransformStamped, TwistStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from tf2_ros import TransformBroadcaster


class DemoKinematicSim(Node):
    def __init__(self):
        super().__init__('mppi_demo_kinematic_sim')
        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self.vx = 0.0
        self.vy = 0.0
        self.wz = 0.0
        self.last_cmd_time = self.get_clock().now()

        self.tf_broadcaster = TransformBroadcaster(self)
        self.odom_pub = self.create_publisher(Odometry, '/odom', 10)
        self.cmd_sub = self.create_subscription(
            TwistStamped, '/cmd_vel', self._on_cmd, 10)

        self.dt = 0.02
        self.integrate_timer = self.create_timer(self.dt, self._integrate)
        self.publish_timer = self.create_timer(0.1, self._publish_odom)
        self.get_logger().info('demo kinematic sim: integrating /cmd_vel (TwistStamped)')

    def _on_cmd(self, msg):
        self.vx = msg.twist.linear.x
        self.vy = msg.twist.linear.y
        self.wz = msg.twist.angular.z
        for value in (self.vx, self.vy, self.wz):
            if not math.isfinite(value):
                self.vx = self.vy = self.wz = 0.0
                return
        self.last_cmd_time = self.get_clock().now()

    def _integrate(self):
        cos_yaw = math.cos(self.yaw)
        sin_yaw = math.sin(self.yaw)
        self.x += (self.vx * cos_yaw - self.vy * sin_yaw) * self.dt
        self.y += (self.vx * sin_yaw + self.vy * cos_yaw) * self.dt
        self.yaw += self.wz * self.dt

        transform = TransformStamped()
        transform.header.stamp = self.get_clock().now().to_msg()
        transform.header.frame_id = 'map'
        transform.child_frame_id = 'base_footprint'
        transform.transform.translation.x = self.x
        transform.transform.translation.y = self.y
        transform.transform.translation.z = 0.0
        transform.transform.rotation.z = math.sin(0.5 * self.yaw)
        transform.transform.rotation.w = math.cos(0.5 * self.yaw)
        self.tf_broadcaster.sendTransform(transform)

    def _publish_odom(self):
        odom = Odometry()
        odom.header.stamp = self.get_clock().now().to_msg()
        odom.header.frame_id = 'map'
        odom.child_frame_id = 'base_footprint'
        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.orientation.z = math.sin(0.5 * self.yaw)
        odom.pose.pose.orientation.w = math.cos(0.5 * self.yaw)
        odom.twist.twist.linear.x = self.vx
        odom.twist.twist.linear.y = self.vy
        odom.twist.twist.angular.z = self.wz
        self.odom_pub.publish(odom)


def main(args=None):
    rclpy.init(args=args)
    node = DemoKinematicSim()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
