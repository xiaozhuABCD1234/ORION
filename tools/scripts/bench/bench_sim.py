#!/usr/bin/env python3
"""Gazebo 无头仿真导航性能基准。

起 `slam.launch.py sim:=true`(Gazebo Harmonic 射线雷达 + 全导航栈),
按内置目标序列发 /goal_pose,统计每段的成功率、规划时延、耗时、速度与全节点 CPU;
输出 <run>/summary.json 与 <run>/report.md。

用法(工作区根目录):
    source /opt/ros/jazzy/setup.bash && source install/setup.bash
    python3 tools/scripts/bench/bench_sim.py
    python3 tools/scripts/bench/bench_sim.py --goals "4,0,0;0,4,1.57" --goal-timeout 60
"""

import argparse
import json
import math
import os
import signal
import subprocess
import sys
import threading
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import bench_common as bc  # noqa: E402


BASE_LAUNCH_ARGS = [
    "sim:=true",
    "use_driver:=false",
    "use_sim_time:=true",
    "sim_headless:=true",
    "rviz:=false",
    "foxglove:=false",
    "rosbridge:=false",
    "console:=false",
    "relocalization:=false",
    "backend_save:=false",
    "pcd_save:=false",
    "save_occupancy_map:=false",
]

READY_MARKERS = [
    "robot model:",
    "planner: footprint",
    "MPPI local planner ready",
    "point_lio_backend started",
]

DEFAULT_GOALS = "4,0,0;0,4,1.57;-4,0,3.14;0,-4,-1.57;6,6,0.79"


class GoalPublisher:
    """用 rclpy 常驻发布节点发目标,避免 ros2 topic pub 的启动抖动影响时延统计。"""

    def __init__(self):
        import rclpy  # noqa: PLC0415
        from rclpy.node import Node
        from rclpy.parameter import Parameter
        from geometry_msgs.msg import PoseStamped

        self._rclpy = rclpy
        if not rclpy.ok():
            rclpy.init(args=[])
        self._PoseStamped = PoseStamped
        self._node = Node("bench_sim_driver",
                          parameter_overrides=[Parameter("use_sim_time", value=True)])
        self._publisher = self._node.create_publisher(PoseStamped, "/goal_pose", 10)
        self._thread = threading.Thread(target=rclpy.spin, args=(self._node,), daemon=True)
        self._thread.start()
        # 等 /clock 到达,避免拿 0 时间做基准
        deadline = time.time() + 30
        while time.time() < deadline:
            if self._node.get_clock().now().nanoseconds > 0:
                break
            time.sleep(0.1)

    def subscriber_count(self):
        return self._publisher.get_subscription_count()

    def publish(self, x, y, yaw):
        message = self._PoseStamped()
        message.header.frame_id = "map"
        stamp = self._node.get_clock().now()
        message.header.stamp = stamp.to_msg()
        message.pose.position.x = float(x)
        message.pose.position.y = float(y)
        message.pose.position.z = 0.0
        message.pose.orientation.z = math.sin(0.5 * yaw)
        message.pose.orientation.w = math.cos(0.5 * yaw)
        sent = time.time()
        self._publisher.publish(message)
        return sent, stamp.nanoseconds

    def sim_now(self):
        return self._node.get_clock().now().nanoseconds / 1e9

    def shutdown(self):
        try:
            if self._rclpy.ok():
                self._rclpy.shutdown()
        except Exception:  # noqa: BLE001
            pass


def parse_goals(text):
    goals = []
    for chunk in text.split(";"):
        chunk = chunk.strip()
        if not chunk:
            continue
        parts = [float(value) for value in chunk.split(",")]
        if len(parts) == 2:
            parts.append(0.0)
        if len(parts) != 3:
            raise ValueError(f"目标格式应为 x,y[,yaw]: {chunk!r}")
        goals.append(tuple(parts))
    return goals


def distance(pose, x, y):
    return math.hypot(pose[2] - x, pose[3] - y)


def yaw_error(pose, yaw):
    return abs(math.remainder(pose[4] - yaw, math.tau))


def build_report(summary):
    lines = [f"# Gazebo 仿真导航性能报告({summary['started_at']})", ""]
    lines.append(f"- 目标数:{len(summary['goals'])};成功 "
                 f"{summary['success_count']}/{len(summary['goals'])};"
                 f"总 wall {summary['wall_s']:.1f} s / sim {bc.fmt(summary['sim_s'], ' s')};"
                 f"RTF {bc.fmt(summary['rtf'])}")
    lines.append(f"- 统计窗口:{summary['cpu']['window_s']} s;"
                 f"整机 CPU mean {bc.fmt(summary['cpu']['system_mean'], ' %')},"
                 f"max {bc.fmt(summary['cpu']['system_max'], ' %')}")
    lines.append(f"- 日志:ERROR {summary['log_levels']['ERROR']} 条,"
                 f"WARN {summary['log_levels']['WARN']} 条(`{summary['launch_log']}`)")
    lines.append("")
    lines.append("## 单目标结果")
    lines.append("")
    rows = []
    for goal in summary["goals"]:
        rows.append([
            goal["index"] + 1,
            f"({goal['x']:.1f}, {goal['y']:.1f}, {goal['yaw']:.2f})",
            "OK" if goal["success"] else "FAIL",
            bc.fmt(goal.get("time_to_goal_sim"), " s"),
            bc.fmt(goal.get("time_to_goal_wall"), " s"),
            bc.fmt(goal.get("final_error"), " m"),
            bc.fmt(goal.get("final_yaw_error"), " rad"),
            bc.fmt(goal.get("path_length"), " m"),
            bc.fmt(goal.get("plan_latency_sim"), " s"),
            goal.get("replans", "—"),
        ])
    lines.append(bc.md_table(
        ["#", "目标(x,y,yaw)", "结果", "仿真耗时", "墙钟耗时", "位置误差", "航向误差", "路径长",
         "规划时延", "重规划次数"], rows))
    lines.append("")
    lines.append("## 全局话题指标")
    lines.append("")
    rows = []
    for name in ("lidar", "odom", "map2d", "path", "trajectory", "cmd_vel"):
        item = summary["topics"].get(name) or {}
        if not item.get("n"):
            continue
        latency = item.get("latency") or {}
        rows.append([name, item["n"], bc.fmt(item.get("rate_sim"), " Hz"),
                     f"{bc.fmt(latency.get('p50'), ' s')} / {bc.fmt(latency.get('p95'), ' s')}",
                     bc.fmt(item.get("max_gap"), " s")])
    lines.append(bc.md_table(["话题", "条数", "速率", "时延 p50/p95", "最大间隔"], rows))
    lines.append("")
    lines.append("## 节点 CPU(/proc 差分,单核=100%)")
    lines.append("")
    rows = []
    for label, item in summary["cpu"]["labels"].items():
        rows.append([label, bc.fmt(item["mean"], " %"), bc.fmt(item["p95"], " %"),
                     bc.fmt(item["max"], " %")])
    lines.append(bc.md_table(["进程/节点", "mean", "p95", "max"], rows))
    lines.append("")
    lines.append("## 判定参考")
    lines.append("")
    for name, ok, detail in summary["checks"]:
        lines.append(f"- [{'PASS' if ok else 'FAIL'}] {name}:{detail}")
    lines.append("")
    return "\n".join(lines)


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--goals", default=DEFAULT_GOALS,
                        help='目标序列 "x,y,yaw;x,y,yaw"')
    parser.add_argument("--goal-timeout", type=float, default=75.0,
                        help="单目标墙钟超时(秒)")
    parser.add_argument("--success-tolerance", type=float, default=0.20)
    parser.add_argument("--success-yaw-tolerance", type=float, default=0.30)
    parser.add_argument("--warmup", type=float, default=3.0,
                        help="建图预热秒数(首个目标前)")
    parser.add_argument("--no-octomap", action="store_true")
    parser.add_argument("--launch-arg", action="append", default=[])
    parser.add_argument("--out-root", default=".bench/results")
    parser.add_argument("--tag", default="")
    parser.add_argument("--domain", type=int, default=43)
    parser.add_argument("--ready-timeout", type=float, default=120.0)
    args = parser.parse_args()

    goals = parse_goals(args.goals)
    stamp = time.strftime("%Y%m%d_%H%M%S")
    tag = f"_{args.tag}" if args.tag else ""
    run_dir = Path(args.out_root) / f"{stamp}_sim{tag}"
    run_dir.mkdir(parents=True, exist_ok=True)

    env = bc.build_env(args.domain)
    # 驱动进程里的 GoalPublisher 用 rclpy,必须和子进程同域;另外 Gazebo 传输层
    # (gz-transport)不认 ROS_DOMAIN_ID,并发仿真会互相串 /clock,用独立 partition 隔离。
    os.environ.update(env)
    env["GZ_PARTITION"] = f"orion_bench_{os.getpid()}_{int(time.time())}"
    launch_log = run_dir / "launch.log"
    probe_log = run_dir / "probe.log"
    probe_json = run_dir / "probe.json"

    launch_args = list(BASE_LAUNCH_ARGS)
    if args.no_octomap:
        launch_args.append("use_octomap:=false")
    launch_args.extend(args.launch_arg)
    launch_cmd = ["ros2", "launch", "bringup", "slam.launch.py", *launch_args]

    print(f"[bench] run dir: {run_dir}")
    print(f"[bench] goals: {goals}")
    print(f"[bench] launch: {' '.join(launch_cmd)}")

    launch = probe = None
    sampler = None
    publisher = None
    started = time.time()
    goal_records = []
    error = None

    # 运行期记录:每 0.25 s 采样一次探针快照(位姿/条数/仿真时钟)
    def snapshot():
        return bc.read_last_probe(probe_json) or {}

    try:
        launch = bc.start_process(launch_cmd, launch_log, env, cwd=bc.WS, name="launch")
        probe = bc.start_process(
            [sys.executable, str(HERE / "bench_probe.py"), "--output", str(probe_json),
             "--use-sim-time", "--snapshot-period", "0.5"],
            probe_log, env, cwd=bc.WS, name="probe")
        sampler = bc.ProcSampler(launch.pid)
        sampler.start()

        bc.wait_log_markers(launch_log, READY_MARKERS, args.ready_timeout, process=launch)
        print("[bench] stack ready, waiting for sensor/odom/TF")
        bc.wait_probe(
            probe_json,
            lambda data: (data.get("counts", {}).get("lidar", 0) > 20
                          and data.get("counts", {}).get("odom", 0) > 10
                          and (data.get("poses") or 0) > 5
                          and data.get("last_events", {}).get("local_status", {})
                          .get("status") == "ready"),
            args.ready_timeout,
            description="lidar+odom+TF map->base_footprint+local costmap")
        publisher = GoalPublisher()
        # 等 DDS 发现完成,否则第一个目标可能在没有匹配订阅时被丢弃
        deadline = time.time() + 15.0
        while time.time() < deadline and publisher.subscriber_count() == 0:
            time.sleep(0.2)
        print(f"[bench] goal subscribers={publisher.subscriber_count()}")
        time.sleep(args.warmup)

        for index, (goal_x, goal_y, goal_yaw) in enumerate(goals):
            data = snapshot()
            pose = data.get("last_pose")
            if pose is None:
                raise RuntimeError("TF map->base_footprint 不可用,无法发目标")
            publish_wall, goal_stamp_ns = publisher.publish(goal_x, goal_y, goal_yaw)
            if publisher.subscriber_count() == 0:
                print("[bench] WARN: /goal_pose 仍无订阅者,目标可能丢失")
            record = {
                "index": index, "x": goal_x, "y": goal_y, "yaw": goal_yaw,
                "publish_wall": publish_wall, "publish_sim": goal_stamp_ns / 1e9,
                "goal_stamp_ns": goal_stamp_ns,
                "start_pose": [pose[2], pose[3], pose[4]],
                "success": False,
            }
            print(f"[bench] goal {index + 1}/{len(goals)}: ({goal_x:.2f}, {goal_y:.2f}, "
                  f"{goal_yaw:.2f}) start=({pose[2]:.2f}, {pose[3]:.2f})")
            goal_records.append(record)

            deadline = time.time() + args.goal_timeout
            last_progress = None
            last_progress_time = time.time()
            while time.time() < deadline:
                data = snapshot()
                pose = data.get("last_pose")
                now = time.time()
                if pose is None:
                    time.sleep(0.2)
                    continue
                current = distance(pose, goal_x, goal_y)
                heading_error = yaw_error(pose, goal_yaw)
                record["last_pose"] = [pose[2], pose[3], pose[4]]
                record["last_error"] = current
                if last_progress is None or current < last_progress - 0.05:
                    last_progress = current
                    last_progress_time = now
                reached = data.get("last_events", {}).get("reached", {})
                if (reached.get("goal_stamp_ns") == goal_stamp_ns
                        and pose[0] >= reached["w"]
                        and current <= args.success_tolerance
                        and heading_error <= args.success_yaw_tolerance):
                    record["success"] = True
                    record["success_wall"] = now
                    record["success_sim"] = data.get("now_sim")
                    record["final_error"] = current
                    print(f"[bench]   reached in {now - publish_wall:.1f} s wall, "
                          f"error {current:.2f} m / {heading_error:.2f} rad")
                    break
                if now - last_progress_time > 12.0:
                    record["stalled"] = True
                time.sleep(0.2)
            if not record["success"]:
                data = snapshot()
                pose = data.get("last_pose")
                record["final_error"] = distance(pose, goal_x, goal_y) if pose else None
                record["final_yaw_error"] = yaw_error(pose, goal_yaw) if pose else None
                print(f"[bench]   TIMEOUT after {args.goal_timeout:.0f} s, "
                      f"error {record['final_error']} m / {record['final_yaw_error']} rad")
            record["end_wall"] = time.time()
            # 让车停稳/规划器切换目标,再发下一个
            time.sleep(1.0)

        time.sleep(2.0)
    except KeyboardInterrupt:
        error = "interrupted"
    except Exception as exception:  # noqa: BLE001
        error = f"{type(exception).__name__}: {exception}"
        print(f"[bench] ERROR: {error}", file=sys.stderr)
    finally:
        def _cleanup(step):
            try:
                step()
            except Exception as exception:  # noqa: BLE001
                print(f"[bench] cleanup warning: {exception}", file=sys.stderr)

        def _stop_probe():
            if probe is not None:
                probe.send_signal(signal.SIGINT)
                try:
                    probe.wait(timeout=15)
                except subprocess.TimeoutExpired:
                    probe.kill()
                bc._close_log(probe)  # noqa: SLF001

        _cleanup(_stop_probe)
        _cleanup(lambda: sampler.stop())
        _cleanup(lambda: sampler.join(timeout=5))
        _cleanup(lambda: publisher.shutdown() if publisher is not None else None)
        _cleanup(lambda: bc.stop_process(launch, timeout=30, label="launch"))

    # ------------------------------------------------------------------ analysis
    end_wall = time.time()
    probe_data = bc.load_json(probe_json) or {}
    events = probe_data.get("events", {})
    pose_events = probe_data.get("pose_events", [])
    clock_events = probe_data.get("clock_events", [])
    sim_span, wall_span = None, None
    window_clock = [event for event in clock_events if event[0] >= started]
    if len(window_clock) > 1 and window_clock[-1][1] > window_clock[0][1]:
        sim_span = (window_clock[-1][1] - window_clock[0][1]) / 1e9
        wall_span = window_clock[-1][0] - window_clock[0][0]
    rtf = sim_span / wall_span if sim_span and wall_span else None

    # 用最终 pose_events 重算每个目标的成功时刻与精确耗时(探针 5 Hz)
    for record in goal_records:
        goal_x, goal_y = record["x"], record["y"]
        start_sim = record.get("publish_sim")
        start_wall = record["publish_wall"]
        finish_wall = record.get("end_wall", end_wall)
        reached = next((event for event in events.get("reached", [])
                        if start_wall <= event["w"] <= finish_wall
                        and event["goal_stamp_ns"] == record["goal_stamp_ns"]), None)
        near = [event for event in pose_events
                if reached and reached["w"] <= event[0] <= finish_wall
                and distance(event, goal_x, goal_y) <= args.success_tolerance
                and yaw_error(event, record["yaw"]) <= args.success_yaw_tolerance]
        if near:
            first = near[0]
            record["success"] = True
            record["success_sim"] = first[1]
            record["time_to_goal_sim"] = round(first[1] - start_sim, 2) if start_sim else None
            record["time_to_goal_wall"] = round(first[0] - record["publish_wall"], 2)
            record["final_error"] = round(distance(first, goal_x, goal_y), 3)
            record["final_yaw_error"] = round(yaw_error(first, record["yaw"]), 3)
        else:
            record["success"] = False
        # 规划时延:目标后第一帧 /planner/path 的 sim 时间戳 - 目标注入 sim 时间
        paths = [event for event in events.get("path", [])
                 if start_wall <= event["w"] <= finish_wall
                 and event.get("goal_stamp_ns") == record["goal_stamp_ns"]]
        if paths and start_sim:
            first_path = paths[0]
            record["plan_latency_sim"] = round(first_path["s"] - start_sim, 2)
            record["path_length"] = first_path.get("length")
            record["path_points"] = first_path.get("points")
            record["replans"] = len(paths) - 1
        # 目标期间轨迹/速度
        traj = [event for event in events.get("trajectory", [])
                if start_wall <= event["w"] <= finish_wall and event.get("points", 0) >= 2]
        cmd = [event for event in events.get("cmd_vel", [])
               if start_wall <= event["w"] <= finish_wall]
        record["trajectory_count"] = len(traj)
        record["cmd_vel_count"] = len(cmd)
        speeds = [math.hypot(event.get("vx", 0.0), event.get("vy", 0.0)) for event in cmd]
        record["max_speed"] = round(max(speeds), 3) if speeds else None
        record["cmd_zero_ratio"] = (round(sum(1 for value in speeds if value < 0.01) / len(speeds), 3)
                                    if speeds else None)

    window_start = (goal_records[0]["publish_wall"] - args.warmup) if goal_records else started
    topics = {name: bc.summarize_topic(topic_events, window_start, end_wall)
              for name, topic_events in events.items()}
    cpu = bc.summarize_cpu(sampler.samples if sampler else [], window_start, end_wall)
    log_levels = bc.count_log_levels(launch_log)
    success_count = sum(1 for record in goal_records if record["success"])
    launch_clean = (launch is not None and launch.returncode == 0 and
                    "process has died" not in launch_log.read_text(encoding="utf-8", errors="replace"))
    for record in goal_records:
        start_x, start_y, start_yaw = record["start_pose"]
        record["motion_required"] = (
            math.hypot(record["x"] - start_x, record["y"] - start_y) > args.success_tolerance
            or abs(math.remainder(record["yaw"] - start_yaw, math.tau)) > args.success_yaw_tolerance)
    checks = [
        ("仿真导航成功率 ≥ 80%", success_count >= max(1, math.ceil(0.8 * len(goals))),
         f"{success_count}/{len(goals)}"),
        ("每目标都有规划路径", len(goal_records) == len(goals) and bool(goals) and
            all(r.get("path_points", 0) > 0 for r in goal_records),
         f"{sum(1 for r in goal_records if r.get('path_points', 0) > 0)}/{len(goals)}"),
        ("执行期间收到有效轨迹", bool(goal_records) and all(
            r.get("trajectory_count", 0) > 0 or not r["motion_required"] for r in goal_records),
         f"有效轨迹 {sum(r.get('trajectory_count', 0) for r in goal_records)} 帧"),
        ("节点正常退出", launch_clean, "检查 launch 退出码及子进程崩溃日志"),
        ("RTF ≥ 0.9", bool(rtf and rtf >= 0.9), f"RTF {bc.fmt(rtf)}"),
        ("整机 CPU < 80%", (cpu.get("system_mean") or 100) < 80,
         f"{bc.fmt(cpu.get('system_mean'), ' %')}"),
    ]

    summary = {
        "kind": "sim",
        "started_at": time.strftime("%Y-%m-%d %H:%M:%S", time.localtime(started)),
        "wall_s": round(end_wall - started, 1),
        "sim_s": round(sim_span, 2) if sim_span else None,
        "rtf": round(rtf, 4) if rtf else None,
        "launch_args": " ".join(launch_args),
        "launch_log": str(launch_log),
        "probe_log": str(probe_log),
        "goals": goal_records,
        "success_count": success_count,
        "topics": topics,
        "cpu": cpu,
        "log_levels": log_levels,
        "checks": checks,
        "error": error,
        "probe_finished": bool(probe_data.get("finished")),
    }
    bc.write_json(run_dir / "summary.json", summary)
    report = build_report(summary)
    bc.write_text(run_dir / "report.md", report)
    print("\n" + report)
    print(f"\n[bench] results: {run_dir}")
    return 1 if error else 0


if __name__ == "__main__":
    sys.exit(main())
