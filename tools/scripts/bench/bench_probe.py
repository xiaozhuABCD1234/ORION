#!/usr/bin/env python3
"""ORION 导航栈性能探针。

订阅链路关键话题,记录:
  * 每话题的消息数、到达间隔(抖动/丢帧)、端到端时延(ROS/sim 时间 now - header.stamp);
  * 传感器->里程计时延: /aft_mapped_to_init 的 stamp - 最近一帧 /livox/lidar 的 stamp;
  * map->base_footprint 位姿轨迹(5 Hz,用于回报导航进度);
  * /clock 进度(用于算 RTF 与 sim/wall 时间轴)。

每 2 s 把不含事件明细的快照原子写入 --output,供驱动脚本判断就绪/进度;
收到 SIGINT/SIGTERM 时写入含全部事件的最终 JSON。

本文件不依赖仓库内自定义消息之外的包,可直接用系统 python3 运行
(bench 脚本负责 source ROS 环境)。
"""

import argparse
import importlib
import json
import os
import signal
import sys
import time

import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.duration import Duration
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time

from geometry_msgs.msg import PoseStamped, Twist
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import PointCloud2
from tf2_ros import Buffer, TransformListener

TOPIC_SPECS = [
    # name, topic, type, sensor_qos, latched, header
    ("lidar", "/livox/lidar", PointCloud2, True, False, True),
    ("imu", "/livox/imu", "sensor_msgs/msg/Imu", True, False, True),
    ("odom", "/aft_mapped_to_init", Odometry, False, False, True),
    ("cloud_body", "/cloud_registered_body", PointCloud2, True, False, True),
    ("map2d", "/occupancy_map_2d/map", OccupancyGrid, False, True, True),
    ("costmap", "/costmap_2d/grid", OccupancyGrid, False, True, True),
    ("path", "/planner/path", Path, False, True, True),
    ("reached", "/planner/reached_goal", PoseStamped, False, True, True),
    ("local_status", "/planner/local_status", "std_msgs/msg/String", False, True, False),
    ("trajectory", "/planner/local_trajectory", "robot_control/msg/LocalTrajectory",
     False, False, True),
    ("cmd_vel", "/cmd_vel", Twist, False, False, False),
    ("profile", "/robot_profile", "robot_model/msg/RobotProfile", False, True, True),
]


def make_qos(sensor, latched):
    if sensor:
        return QoSProfile(depth=50,
                          reliability=ReliabilityPolicy.BEST_EFFORT,
                          durability=DurabilityPolicy.VOLATILE,
                          history=HistoryPolicy.KEEP_LAST)
    if latched:
        return QoSProfile(depth=5,
                          reliability=ReliabilityPolicy.RELIABLE,
                          durability=DurabilityPolicy.TRANSIENT_LOCAL,
                          history=HistoryPolicy.KEEP_LAST)
    return QoSProfile(depth=50,
                      reliability=ReliabilityPolicy.RELIABLE,
                      durability=DurabilityPolicy.VOLATILE,
                      history=HistoryPolicy.KEEP_LAST)


def import_msg_type(spec):
    if not isinstance(spec, str):
        return spec
    module, _, cls = spec.partition("/msg/")
    return getattr(importlib.import_module(module + ".msg"), cls)


def stamp_ns(msg):
    header = getattr(msg, "header", None)
    if header is None:
        return 0
    return int(header.stamp.sec) * 1_000_000_000 + int(header.stamp.nanosec)


def yaw_from_quaternion(q):
    import math
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


class BenchProbe(Node):
    def __init__(self, use_sim_time, snapshot_period=2.0, rate_window=2.0):
        super().__init__("bench_probe",
                         parameter_overrides=[Parameter("use_sim_time", value=bool(use_sim_time))])
        self.start_wall = time.time()
        self.snapshot_period = snapshot_period
        self.rate_window = rate_window
        self.done = False
        self.events = {}   # name -> list[dict]
        self.counts = {}   # name -> int
        self.last_lidar_stamp_ns = 0
        self.clock = []    # [wall, sim]
        self.poses = []    # [wall, sim, x, y, yaw]
        self.tf_first_sim = None
        self.last_snapshot_wall = 0.0
        self.subs = []
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self, spin_thread=False)
        self.create_subscription(Clock, "/clock", self._on_clock, make_qos(True, False))

        for name, topic, spec, sensor, latched, _has_header in TOPIC_SPECS:
            msg_type = import_msg_type(spec)
            self.events[name] = []
            self.counts[name] = 0
            self.subs.append(self.create_subscription(
                msg_type, topic, lambda msg, n=name, h=_has_header: self._on_msg(n, msg, h),
                make_qos(sensor, latched)))

        self.create_timer(1.0 / 5.0, self._sample_pose)

    # ------------------------------------------------------------------ callbacks
    def _now_ns(self):
        return self.get_clock().now().nanoseconds

    def _on_clock(self, msg: Clock):
        wall = time.time()
        sim = int(msg.clock.sec) * 1_000_000_000 + int(msg.clock.nanosec)
        if sim > 0:
            self.clock.append([wall, sim])

    def _on_msg(self, name, msg, has_header):
        wall = time.time()
        now = self._now_ns()
        stamp = stamp_ns(msg) if has_header else 0
        latency = None
        if stamp > 0 and now > 0 and now >= stamp:
            latency = (now - stamp) / 1e9
        event = {"w": round(wall, 6), "s": now / 1e9, "l": latency}
        if name == "lidar":
            self.last_lidar_stamp_ns = stamp
        elif name == "odom":
            if self.last_lidar_stamp_ns > 0 and stamp > 0:
                event["sensor_to_odom"] = (stamp - self.last_lidar_stamp_ns) / 1e9
        elif name == "path":
            event["points"] = len(msg.poses)
            event["length"] = polyline_length(msg.poses)
            if msg.poses:
                event["goal_stamp_ns"] = stamp_ns(msg.poses[-1])
        elif name == "reached":
            event["goal_stamp_ns"] = stamp
        elif name == "local_status":
            event["status"] = msg.data
        elif name == "trajectory":
            event["points"] = len(msg.poses)
            if msg.poses:
                event["start"] = [round(msg.poses[0].x, 3), round(msg.poses[0].y, 3)]
                event["end"] = [round(msg.poses[-1].x, 3), round(msg.poses[-1].y, 3)]
                event["span"] = round(
                    ((msg.poses[-1].x - msg.poses[0].x) ** 2
                     + (msg.poses[-1].y - msg.poses[0].y) ** 2) ** 0.5, 3)
            if msg.linear_velocity:
                event["v0"] = round(msg.linear_velocity[0], 3)
                event["vmax"] = round(max(abs(value) for value in msg.linear_velocity), 3)
            if msg.angular_velocity:
                event["w0"] = round(msg.angular_velocity[0], 3)
        elif name == "map2d":
            event["width"] = msg.info.width
            event["height"] = msg.info.height
        elif name == "cmd_vel":
            event["vx"] = msg.linear.x
            event["vy"] = msg.linear.y
            event["wz"] = msg.angular.z
        self.counts[name] += 1
        self.events[name].append(event)

    def _sample_pose(self):
        try:
            transform = self.tf_buffer.lookup_transform(
                "map", "base_footprint", Time(), timeout=Duration(seconds=0.0))
        except Exception:
            return
        sim = self.get_clock().now().nanoseconds / 1e9
        wall = time.time()
        translation = transform.transform.translation
        yaw = yaw_from_quaternion(transform.transform.rotation)
        if self.tf_first_sim is None and sim > 0:
            self.tf_first_sim = sim
        self.poses.append([round(wall, 6), round(sim, 6), round(translation.x, 5),
                           round(translation.y, 5), round(yaw, 5)])

    # ------------------------------------------------------------------ output
    def _snapshot(self, include_events):
        now = time.time()
        data = {
            "start_wall": self.start_wall,
            "now_wall": now,
            "now_sim": self.get_clock().now().nanoseconds / 1e9,
            "counts": dict(self.counts),
            "clock": {"count": len(self.clock),
                      "last": self.clock[-1] if self.clock else None},
            "poses": len(self.poses),
            "last_pose": self.poses[-1] if self.poses else None,
            "last_events": {name: topic_events[-1]
                            for name, topic_events in self.events.items() if topic_events},
            "tf_first_sim": self.tf_first_sim,
        }
        if include_events:
            data.update({
                "events": self.events,
                "clock_events": self.clock,
                "pose_events": self.poses,
                "finished": True,
            })
        else:
            data["finished"] = False
        tmp = self.output_path + ".tmp"
        with open(tmp, "w", encoding="utf-8") as stream:
            json.dump(data, stream)
        os.replace(tmp, self.output_path)
        self.last_snapshot_wall = now

    def maybe_snapshot(self):
        if time.time() - self.last_snapshot_wall >= self.snapshot_period:
            self._snapshot(False)


def polyline_length(poses):
    import math
    total = 0.0
    for prev, cur in zip(poses, poses[1:]):
        total += math.hypot(cur.pose.position.x - prev.pose.position.x,
                            cur.pose.position.y - prev.pose.position.y)
    return round(total, 4)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--output", required=True)
    parser.add_argument("--use-sim-time", action="store_true")
    parser.add_argument("--duration", type=float, default=0.0,
                        help=">0 时到点自动退出(秒,wall)")
    parser.add_argument("--snapshot-period", type=float, default=2.0)
    args = parser.parse_args()

    rclpy.init(args=[])
    probe = BenchProbe(use_sim_time=args.use_sim_time,
                       snapshot_period=args.snapshot_period)
    probe.output_path = os.path.abspath(args.output)

    stop = {"flag": False}

    def handler(_signum, _frame):
        stop["flag"] = True

    signal.signal(signal.SIGINT, handler)
    signal.signal(signal.SIGTERM, handler)

    deadline = time.time() + args.duration if args.duration > 0 else None
    try:
        while not stop["flag"]:
            rclpy.spin_once(probe, timeout_sec=0.1)
            probe.maybe_snapshot()
            if deadline is not None and time.time() >= deadline:
                break
    finally:
        stop["flag"] = True
        try:
            probe._snapshot(True)
        except Exception as error:  # 写盘失败也要退出,驱动脚本会看到 finish 缺失
            print(f"[probe] final snapshot failed: {error}", file=sys.stderr, flush=True)
        probe.destroy_node()
        rclpy.shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
