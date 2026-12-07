#!/usr/bin/env python3
"""回放真实 rosbag,跑 ORION 导航全栈,统计性能。

用法(在工作区根目录):
    source /opt/ros/jazzy/setup.bash
    source install/setup.bash
    python3 tools/scripts/bench/bench_bag.py bags/bag_20261127_104540 --rate 1.0

做的事:
  1. 起 slam.launch.py(无真实驱动,use_sim_time,关闭 UI/网络桥/重定位);
  2. 起 bench_probe 与 CPU 采样器;
  3. ros2 bag play --clock 回放;
  4. (默认)回放 30 s 后按当前位姿注入目标,测真实地图上的规划/MPPI 响应;
     规划失败时按候选方向/距离重试,并统计失败原因;
  5. 收尾后输出 <run>/summary.json 与 <run>/report.md。

指标口径:时延用 ROS(sim)时间,CPU% 以单核为 100%,RTF = bag 时间/墙钟时间。
"""

import argparse
import json
import math
import re
import signal
import subprocess
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import bench_common as bc  # noqa: E402


BASE_LAUNCH_ARGS = [
    "sim:=false",
    "use_driver:=false",
    "use_sim_time:=true",
    "rviz:=false",
    "foxglove:=false",
    "rosbridge:=false",
    "console:=false",
    "relocalization:=false",
    "backend_save:=false",
    "pcd_save:=false",
]

# 真机 bag 里 TF map->base_footprint 要等 point_lio 收到数据才出现,所以 MPPI 的
# "ready"(依赖局部代价地图激活)不在启动就绪条件里,等回放开始后再等。
READY_MARKERS = [
    "robot model:",
    "planner: footprint",
    "point_lio_backend started",
]

PLANNER_PATTERNS = {
    "raw_path_check": r"raw path fails footprint check",
    "no_path": r"planner: no path",
    "inside_inflated": r"inside inflated obstacle",
    "goal_too_close": r"goal too close",
    "smoothed_rejected": r"smoothed path rejected",
}


def count_patterns(text, patterns):
    return {name: len(re.findall(pattern, text)) for name, pattern in patterns.items()}


def publish_goal(env, x, y, yaw, timeout=15.0):
    half = 0.5 * yaw
    message = (
        "{header: {frame_id: 'map'}, pose: {position: {x: %.3f, y: %.3f, z: 0.0}, "
        "orientation: {x: 0.0, y: 0.0, z: %.6f, w: %.6f}}}"
        % (x, y, math.sin(half), math.cos(half))
    )
    cmd = ["ros2", "topic", "pub", "--once", "/goal_pose",
           "geometry_msgs/msg/PoseStamped", message]
    started = time.time()
    try:
        result = subprocess.run(cmd, cwd=str(bc.WS), env=env, capture_output=True,
                                text=True, timeout=timeout)
        return started, result.returncode, (result.stderr or "").strip()[-400:]
    except subprocess.TimeoutExpired:
        return started, -1, "ros2 topic pub timeout"


def window_clock(clock_events, start_wall, end_wall):
    window = [entry for entry in clock_events if start_wall <= entry[0] <= end_wall]
    if len(window) < 2 or window[-1][1] <= window[0][1]:
        return None, None
    return (window[-1][1] - window[0][1]) / 1e9, window[-1][0] - window[0][0]


def build_report(summary):
    topics = summary["topics"]
    cpu = summary["cpu"]
    lines = [f"# bag 回放性能报告: `{summary['bag_name']}`", ""]
    lines.append(f"- 回放速率:{summary['rate']}x;播放时长:{summary['wall_s']:.1f} s wall / "
                 f"{bc.fmt(summary['sim_s'], ' s', 1)} sim;"
                 f"RTF(播放段):{bc.fmt(summary['rtf'])}")
    lines.append(f"- bag 原始时长:{summary['bag_duration_s']:.1f} s;"
                 f"统计窗口(预热 {summary['warmup_s']} s 后):{summary['cpu']['window_s']} s")
    lines.append(f"- 启动参数:`{summary['launch_args']}`")
    lines.append(f"- 日志 ERROR {summary['log_levels']['ERROR']} 条 / "
                 f"WARN {summary['log_levels']['WARN']} 条(`{summary['launch_log']}`);"
                 f"其中收尾阶段生命周期竞争 {summary.get('shutdown_noise', 0)} 条")
    lines.append("")
    lines.append("## 话题吞吐与时延")
    lines.append("")
    rows = []
    for name in ("lidar", "imu", "odom", "cloud_body", "map2d", "costmap", "path",
                 "trajectory", "cmd_vel"):
        item = topics.get(name) or {}
        if not item.get("n"):
            continue
        latency = item.get("latency") or {}
        rows.append([
            name, item["n"], bc.fmt(item.get("rate_sim"), " Hz"),
            f"{bc.fmt(latency.get('p50'), ' s')} / {bc.fmt(latency.get('p95'), ' s')} / "
            f"{bc.fmt(latency.get('max'), ' s')}",
            bc.fmt(item.get("max_gap"), " s"),
        ])
    lines.append(bc.md_table(["话题", "条数", "速率(sim)", "时延 p50/p95/max", "最大间隔"], rows))
    odom = topics.get("odom") or {}
    lidar = topics.get("lidar") or {}
    sensor = (odom.get("sensor_to_odom") or {})
    if sensor:
        lines.append("")
        lines.append(f"- 传感器→里程计(帧 stamp→odom stamp):p50 {bc.fmt(sensor.get('p50'), ' s')},"
                     f" p95 {bc.fmt(sensor.get('p95'), ' s')}, max {bc.fmt(sensor.get('max'), ' s')}"
                     "(Mid-360 帧头到帧尾本身约 100 ms,该值 ≈ 1 帧时长属正常)")
    if lidar.get("n") and odom.get("n"):
        lines.append(f"- 里程计/雷达条数比:{odom['n'] / lidar['n']:.3f}(≈1 表示每帧都出了里程计)")
    lines.append("")
    lines.append("## 节点 CPU(/proc 差分,单核=100%)")
    lines.append("")
    rows = []
    for label, item in cpu["labels"].items():
        rows.append([label, bc.fmt(item["mean"], " %"), bc.fmt(item["p95"], " %"),
                     bc.fmt(item["max"], " %")])
    lines.append(bc.md_table(["进程/节点", "mean", "p95", "max"], rows))
    lines.append("")
    lines.append(f"- 导航节点合计 mean {bc.fmt(cpu['total_node_mean'], ' %')};"
                 f"整机 CPU mean {bc.fmt(cpu['system_mean'], ' %')}, max {bc.fmt(cpu['system_max'], ' %')}")
    goal = summary.get("goal")
    if goal:
        lines.append("")
        lines.append("## 回放中规划/MPPI 响应")
        lines.append("")
        attempts = goal.get("attempts") or []
        rows = []
        for attempt in attempts:
            point = (attempt.get("points") or 0)
            rows.append([
                attempt["index"] + 1,
                f"d={attempt['distance']:.1f} m, yaw{attempt['yaw_offset']:+.0f}°",
                f"({attempt['x']:.2f}, {attempt['y']:.2f})",
                "有效" if point > 0 else "空路径",
                point,
                bc.fmt(attempt.get("length"), " m"),
                bc.fmt(attempt.get("goal_to_path_wall"), " s"),
            ])
        lines.append(bc.md_table(["#", "候选", "目标", "结果", "路径点", "路径长",
                                  "目标→路径(墙钟)"], rows))
        valid = goal.get("valid")
        if valid:
            traj = goal.get("trajectory") or {}
            cmd = goal.get("cmd_vel") or {}
            lines.append("")
            lines.append(f"- 首个有效规划(第 {valid['index'] + 1} 次尝试):"
                         f"{valid.get('points')} 点 / {bc.fmt(valid.get('length'), ' m')};"
                         f"目标→路径 {bc.fmt(valid.get('goal_to_path_wall'), ' s')}(含 CLI 发布开销)")
            lines.append(f"- MPPI 轨迹 {summary['goal']['trajectory_nonempty']}/"
                         f"{summary['goal']['trajectory_total']} 帧非空;"
                         f"最大线速度 {bc.fmt(goal.get('cmd_speed_max'), ' m/s')},"
                         f"最大角速度 {bc.fmt(goal.get('cmd_wz_max'), ' rad/s')};"
                         f"轨迹时延 p95 {bc.fmt((traj.get('latency') or {}).get('p95'), ' s')}")
        else:
            lines.append("")
            lines.append("- 所有候选目标都未得到通过轮廓校验的路径,MPPI 无有效轨迹。")
            counters = goal.get("planner_warnings") or {}
            lines.append("- 规划失败原因(日志计数):"
                         + ", ".join(f"{k}={v}" for k, v in counters.items()))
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
    parser.add_argument("bag", help="bag 目录(可相对工作区/bags)")
    parser.add_argument("--rate", type=float, default=1.0)
    parser.add_argument("--start-offset", type=float, default=0.0)
    parser.add_argument("--playback-duration", type=float, default=0.0,
                        help="只回放前 N 秒(bag 时间);0 = 整个 bag")
    parser.add_argument("--warmup", type=float, default=8.0)
    parser.add_argument("--goal", dest="goal", action="store_true", default=True)
    parser.add_argument("--no-goal", dest="goal", action="store_false")
    parser.add_argument("--goal-after", type=float, default=30.0,
                        help="回放开始后多少秒注入首个目标")
    parser.add_argument("--goal-distance", type=float, default=2.5)
    parser.add_argument("--goal-attempts", type=int, default=7)
    parser.add_argument("--goal-retry-interval", type=float, default=5.0)
    parser.add_argument("--no-octomap", action="store_true")
    parser.add_argument("--launch-arg", action="append", default=[],
                        help="追加 launch 参数,如 --launch-arg use_octomap:=false")
    parser.add_argument("--out-root", default=".bench/results")
    parser.add_argument("--tag", default="")
    parser.add_argument("--domain", type=int, default=42)
    parser.add_argument("--ready-timeout", type=float, default=90.0)
    args = parser.parse_args()

    bag = bc.resolve_bag(args.bag)
    if not (bag / "metadata.yaml").exists():
        raise SystemExit(f"不是 rosbag2 目录: {bag}")
    metadata = bc.read_bag_metadata(bag)
    stamp = time.strftime("%Y%m%d_%H%M%S")
    tag = f"_{args.tag}" if args.tag else ""
    run_dir = Path(args.out_root) / f"{stamp}_{bag.name}_r{args.rate:g}{tag}"
    run_dir.mkdir(parents=True, exist_ok=True)

    env = bc.build_env(args.domain)
    launch_log = run_dir / "launch.log"
    play_log = run_dir / "play.log"
    probe_log = run_dir / "probe.log"
    probe_json = run_dir / "probe.json"

    launch_args = list(BASE_LAUNCH_ARGS)
    if args.no_octomap:
        launch_args.append("use_octomap:=false")
    launch_args.extend(args.launch_arg)

    launch_cmd = ["ros2", "launch", "bringup", "slam.launch.py", *launch_args]
    play_cmd = ["ros2", "bag", "play", str(bag), "--clock", "-r", str(args.rate)]
    if args.start_offset > 0:
        play_cmd += ["--start-offset", str(args.start_offset)]
    if args.playback_duration > 0:
        play_cmd += ["--playback-duration", str(args.playback_duration)]

    print(f"[bench] run dir: {run_dir}")
    print(f"[bench] bag: {bag} ({metadata['duration_s']:.1f} s) rate={args.rate}")
    print(f"[bench] launch: {' '.join(launch_cmd)}")

    launch = probe = play = None
    sampler = None
    started = time.time()
    play_start_wall = play_end_wall = None
    goal_attempts = []
    error = None

    # 候选目标:先正前方,失败后换近距/侧向,尽量在真实地图上拿到一条有效路径
    candidates = [
        (args.goal_distance, 0.0),
        (1.2, 0.0),
        (2.0, 0.0),
        (1.5, math.pi / 3.0),
        (1.5, -math.pi / 3.0),
        (1.0, math.pi / 2.0),
        (1.0, -math.pi / 2.0),
    ][:max(0, args.goal_attempts)]
    next_attempt_at = args.goal_after
    attempt_index = 0
    valid_path_seen = False

    try:
        launch = bc.start_process(launch_cmd, launch_log, env, cwd=bc.WS, name="launch")
        probe = bc.start_process(
            [sys.executable, str(HERE / "bench_probe.py"), "--output", str(probe_json),
             "--use-sim-time"],
            probe_log, env, cwd=bc.WS, name="probe")
        sampler = bc.ProcSampler(launch.pid)
        sampler.start()

        bc.wait_log_markers(launch_log, READY_MARKERS, args.ready_timeout, process=launch)
        print("[bench] stack ready, starting bag playback")
        time.sleep(2.0)

        play_start_wall = time.time()
        play = bc.start_process(play_cmd, play_log, env, cwd=bc.WS, name="bag_play")
        time.sleep(1.0)
        if play.poll() is not None:
            tail = (Path(play_log).read_text(encoding="utf-8", errors="replace")
                    .strip().splitlines()[-6:])
            raise RuntimeError(f"ros2 bag play 立即退出(code={play.returncode}): "
                               + " / ".join(tail))

        # 等 point_lio 出第一帧里程计,再等 MPPI 在真实 TF 上完成激活(用于轨迹指标)
        bc.wait_probe(
            probe_json,
            lambda data: data.get("counts", {}).get("odom", 0) > 3,
            60.0, description="first odometry from bag")
        try:
            bc.wait_log_markers(launch_log, ["MPPI local planner ready"], 30.0, process=launch)
        except TimeoutError:
            print("[bench] WARN: MPPI 未在 30 s 内就绪,继续回放(轨迹指标可能为空)")

        while True:
            now = time.time()
            if play.poll() is not None:
                break
            snapshot = bc.read_last_probe(probe_json) or {}
            counts = snapshot.get("counts") or {}
            last_events = snapshot.get("last_events") or {}
            elapsed = now - play_start_wall

            if (args.goal and not valid_path_seen and attempt_index < len(candidates)
                    and elapsed >= next_attempt_at):
                pose = snapshot.get("last_pose")
                if pose:
                    distance, offset = candidates[attempt_index]
                    yaw = pose[4] + offset
                    goal_x = pose[2] + math.cos(yaw) * distance
                    goal_y = pose[3] + math.sin(yaw) * distance
                    publish_wall, rc, detail = publish_goal(env, goal_x, goal_y, yaw)
                    attempt = {
                        "index": attempt_index, "x": goal_x, "y": goal_y, "yaw": yaw,
                        "distance": distance, "yaw_offset": math.degrees(offset),
                        "publish_wall": publish_wall, "after_s": elapsed,
                        "publish_rc": rc, "publish_detail": detail,
                        "path_before": counts.get("path", 0),
                    }
                    goal_attempts.append(attempt)
                    print(f"[bench] goal attempt {attempt_index + 1}/{len(candidates)}: "
                          f"({goal_x:.2f}, {goal_y:.2f}) d={distance:.1f} "
                          f"yaw{math.degrees(offset):+.0f}° rc={rc}")
                    attempt_index += 1
                    next_attempt_at = elapsed + args.goal_retry_interval

            # 用快照里最新一条 /planner/path 判断是否已经拿到非空路径;归属到哪次
            # 尝试留到收尾分析(按尝试时间窗口),避免把后一次的成功算到前一次头上。
            if goal_attempts and not valid_path_seen:
                last_path = last_events.get("path")
                if last_path and (last_path.get("points") or 0) > 0:
                    valid_path_seen = True
                    print("[bench] valid path found after "
                          f"{len(goal_attempts)} attempt(s)")
            time.sleep(0.2)

        play_end_wall = time.time()
        print(f"[bench] playback ended after {play_end_wall - play_start_wall:.1f} s wall")
        time.sleep(3.0)
    except KeyboardInterrupt:
        error = "interrupted"
    except Exception as exception:  # noqa: BLE001 - 无论失败都要落盘已采到的数据
        error = f"{type(exception).__name__}: {exception}"
        print(f"[bench] ERROR: {error}", file=sys.stderr)
        play_end_wall = time.time()
    finally:
        # 每一步都单独兜底:采集阶段出错时也必须把进程收干净,否则残留节点会污染下一次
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
        _cleanup(lambda: bc.stop_process(play, timeout=10, label="bag_play"))
        _cleanup(lambda: bc.stop_process(launch, timeout=30, label="launch"))

    # ------------------------------------------------------------------ analysis
    probe_data = bc.load_json(probe_json) or {}
    events = probe_data.get("events", {})
    clock_events = probe_data.get("clock_events", [])
    start_wall = (play_start_wall or started) + args.warmup
    end_wall = play_end_wall or time.time()
    if end_wall <= start_wall:
        start_wall = (play_start_wall or started)
    sim_span, wall_span = window_clock(clock_events, start_wall, end_wall)
    rtf = sim_span / wall_span if sim_span and wall_span else None

    topics = {}
    for name, topic_events in events.items():
        topics[name] = bc.summarize_topic(topic_events, start_wall, end_wall)
    cpu = bc.summarize_cpu(sampler.samples if sampler else [], start_wall, end_wall)
    log_levels = bc.count_log_levels(launch_log)
    try:
        log_text = launch_log.read_text(encoding="utf-8", errors="replace")
    except FileNotFoundError:
        log_text = ""
    planner_warnings = count_patterns(log_text, PLANNER_PATTERNS)
    shutdown_noise = len(re.findall(
        r"process has died|context is invalid|terminate called|class_loader", log_text))

    goal_summary = None
    if goal_attempts:
        valid = None
        # 每次尝试只看它到下一次尝试之间的响应,避免把后一次的成功算到前一次头上
        for index, attempt in enumerate(goal_attempts):
            if index + 1 < len(goal_attempts):
                window_end = goal_attempts[index + 1]["publish_wall"]
            else:
                window_end = attempt["publish_wall"] + args.goal_retry_interval
            path_events = [event for event in events.get("path", [])
                           if attempt["publish_wall"] <= event.get("w", 0) <= window_end
                           and (event.get("points") or 0) > 0]
            first_path = path_events[0] if path_events else None
            if first_path is not None:
                attempt["points"] = first_path.get("points")
                attempt["length"] = first_path.get("length")
                attempt["goal_to_path_wall"] = round(
                    first_path["w"] - attempt["publish_wall"], 3)
                valid = attempt if valid is None else valid
            else:
                attempt["points"] = 0
                attempt["length"] = None
                attempt["goal_to_path_wall"] = None
        valid_wall = valid["publish_wall"] if valid else None
        trajectory_events = [event for event in events.get("trajectory", [])
                             if valid_wall is not None
                             and valid_wall <= event.get("w", 0) <= valid_wall + 30.0]
        cmd_events = [event for event in events.get("cmd_vel", [])
                      if valid_wall is not None
                      and valid_wall <= event.get("w", 0) <= valid_wall + 30.0]
        traj_nonempty = sum(1 for event in trajectory_events if (event.get("points") or 0) > 0)
        linear = [math.hypot(event.get("vx", 0.0), event.get("vy", 0.0))
                  for event in cmd_events]
        angular = [abs(event.get("wz", 0.0)) for event in cmd_events]
        goal_summary = {
            "attempts": goal_attempts,
            "valid": valid,
            "planner_warnings": planner_warnings,
            "trajectory": bc.summarize_topic(trajectory_events, valid_wall or 0,
                                             (valid_wall or 0) + 30.0),
            "trajectory_nonempty": traj_nonempty,
            "trajectory_total": len(trajectory_events),
            "cmd_vel": bc.summarize_topic(cmd_events, valid_wall or 0,
                                          (valid_wall or 0) + 30.0),
            "cmd_nonzero": sum(1 for value in linear if value > 0.01),
            "cmd_speed_max": round(max(linear), 3) if linear else None,
            "cmd_wz_max": round(max(angular), 3) if angular else None,
        }

    lidar = topics.get("lidar") or {}
    odom = topics.get("odom") or {}
    latency = odom.get("latency") or {}
    checks = []
    lidar_rate = lidar.get("rate_sim")
    if lidar_rate:
        checks.append(("雷达输入完整", lidar_rate > 8.0, f"{lidar_rate:.2f} Hz(期望 10 Hz)"))
    odom_rate = odom.get("rate_sim")
    if odom_rate:
        ratio = odom_rate / lidar_rate if lidar_rate else 0.0
        checks.append(("里程计跟得上雷达", ratio > 0.95,
                       f"{odom_rate:.2f} Hz,占雷达 {ratio * 100:.1f}%"))
    if latency:
        checks.append(("里程计时延 p95 < 100 ms", latency.get("p95", 99) < 0.1,
                       f"p95 {latency.get('p95', 0) * 1000:.1f} ms"))
    if rtf:
        checks.append(("回放实时(RTF≥0.98)", rtf >= 0.98, f"RTF {rtf:.3f}"))
    if cpu.get("system_mean") is not None:
        checks.append(("整机 CPU < 80%", cpu["system_mean"] < 80.0,
                       f"{cpu['system_mean']:.1f}%"))
    if goal_summary is not None:
        checks.append(("目标可规划出有效路径", bool(goal_summary["valid"]),
                       f"有效尝试 {sum(1 for a in goal_attempts if a.get('points'))}"
                       f"/{len(goal_attempts)}"))

    summary = {
        "kind": "bag",
        "bag": str(bag),
        "bag_name": bag.name,
        "bag_duration_s": metadata["duration_s"],
        "rate": args.rate,
        "start_offset": args.start_offset,
        "playback_duration": args.playback_duration,
        "warmup_s": args.warmup,
        "wall_s": round((play_end_wall or time.time()) - (play_start_wall or started), 2),
        "sim_s": round(sim_span, 3) if sim_span else None,
        "rtf": round(rtf, 4) if rtf else None,
        "started_at": time.strftime("%Y-%m-%d %H:%M:%S", time.localtime(started)),
        "launch_args": " ".join(launch_args),
        "launch_log": str(launch_log),
        "play_log": str(play_log),
        "error": error,
        "topics": topics,
        "cpu": cpu,
        "goal": goal_summary,
        "log_levels": log_levels,
        "shutdown_noise": shutdown_noise,
        "checks": checks,
        "probe_finished": bool(probe_data.get("finished")),
    }
    bc.write_json(run_dir / "summary.json", summary)
    report = build_report(summary)
    bc.write_text(run_dir / "report.md", report)
    print("\n" + report)
    print(f"\n[bench] results: {run_dir}")
    if error:
        return 1
    return 0


if __name__ == "__main__":
    sys.exit(main())
