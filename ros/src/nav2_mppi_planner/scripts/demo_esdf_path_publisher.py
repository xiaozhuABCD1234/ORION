#!/usr/bin/env python3
"""Synthetic global path + local ESDF feeder used by local_planner_demo.launch.py.

Publishes (latched, 10 Hz):
  /planner/path         nav_msgs/Path          3 m straight path along +x from (0, 0)
  /esdf/local/distance  sensor_msgs/Image      32FC1, 6 m x 6 m window, 0.05 m
  /esdf/local/meta      nav_msgs/MapMetaData   same stamp as the image
  /costmap_2d/obstacle_grid instead of the ESDF topics in obstacle_grid mode

The ESDF layout matches the esdf package: row-major, row 0 is the minimum-y row, cell
(mx, my) spans [origin + res * (mx, my), origin + res * (mx + 1, my + 1)). Two obstacles are
placed beside the path so obstacles critics are exercised while the robot can still drive
forward (the goal is to show a non-zero, finite /cmd_vel without any other stack running).

This file is a demo helper only; it is not used by the production launch file.
"""

import array
import math

import rclpy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import MapMetaData, OccupancyGrid, Path
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image


class DemoEsdfPathPublisher(Node):
    def __init__(self):
        super().__init__('mppi_demo_feeder')
        mode = self.declare_parameter('obstacle_mode', 'esdf_clearance').value

        self.resolution = 0.05
        self.width = 120
        self.height = 120
        self.origin_x = -2.0
        self.origin_y = -2.0
        self.max_distance = 3.0
        self.obstacles = [
            # (x, y, radius): keep the +x corridor at y = 0 clear.
            (1.2, 1.1, 0.35),
            (2.2, -1.2, 0.30),
            (-0.4, -0.9, 0.25),
        ]
        self.goal_x = 3.0

        latched = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        self.path_pub = self.create_publisher(Path, '/planner/path', latched)
        self.path = self._make_path()
        distance = self._make_esdf()
        self.grid_pub = None
        if mode == 'obstacle_grid':
            self.grid_pub = self.create_publisher(OccupancyGrid, '/costmap_2d/obstacle_grid', latched)
            self.obstacle_cells = [100 if value == 0.0 else 0 for value in distance]
        else:
            self.image_pub = self.create_publisher(Image, '/esdf/local/distance', latched)
            self.meta_pub = self.create_publisher(MapMetaData, '/esdf/local/meta', latched)
            self.esdf_bytes = distance.tobytes()

        self.timer = self.create_timer(0.1, self._publish)
        self.get_logger().info(
            'demo feeder: path -> (%.1f, 0), ESDF %.0fx%.0f m, %d synthetic obstacles'
            % (self.goal_x, self.width * self.resolution, self.height * self.resolution,
               len(self.obstacles)))
        self._publish()

    def _stamp(self):
        return self.get_clock().now().to_msg()

    def _make_path(self):
        path = Path()
        path.header.frame_id = 'map'
        steps = int(round(self.goal_x / 0.1))
        for i in range(steps + 1):
            pose = PoseStamped()
            pose.header.frame_id = 'map'
            pose.pose.position.x = 0.1 * i
            pose.pose.position.y = 0.0
            pose.pose.orientation.w = 1.0
            path.poses.append(pose)
        return path

    def _make_esdf(self):
        values = array.array('f', [0.0] * (self.width * self.height))
        for my in range(self.height):
            world_y = self.origin_y + (my + 0.5) * self.resolution
            for mx in range(self.width):
                world_x = self.origin_x + (mx + 0.5) * self.resolution
                distance = self.max_distance
                for (ox, oy, radius) in self.obstacles:
                    clearance = math.hypot(world_x - ox, world_y - oy) - radius
                    distance = min(distance, clearance)
                values[my * self.width + mx] = max(0.0, distance)
        return values

    def _publish(self):
        stamp = self._stamp()

        self.path.header.stamp = stamp
        self.path_pub.publish(self.path)

        meta = MapMetaData()
        meta.map_load_time = stamp
        meta.resolution = float(self.resolution)
        meta.width = self.width
        meta.height = self.height
        meta.origin.position.x = self.origin_x
        meta.origin.position.y = self.origin_y
        meta.origin.position.z = 0.0
        meta.origin.orientation.w = 1.0
        if self.grid_pub is not None:
            grid = OccupancyGrid(header=self.path.header, info=meta, data=self.obstacle_cells)
            self.grid_pub.publish(grid)
            return

        image = Image()
        image.header = self.path.header
        image.height = self.height
        image.width = self.width
        image.encoding = '32FC1'
        image.is_bigendian = 0
        image.step = self.width * 4
        image.data = self.esdf_bytes
        self.image_pub.publish(image)
        self.meta_pub.publish(meta)


def main(args=None):
    rclpy.init(args=args)
    node = DemoEsdfPathPublisher()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
