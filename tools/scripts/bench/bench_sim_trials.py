#!/usr/bin/env python3
"""Gazebo 多目标导航基准:每个目标一个独立仿真会话(reset-per-trial)。

为什么按目标重开会话:每个目标都从相同的初始状态(世界、地图、机器人位姿)开始,
成功率/耗时可以直接横向比较,也便于把“某个目标本身难”与“连续目标状态耦合”分开;
背靠背多目标的整体表现仍可用 `bench_sim.py --goals "..."` 一次跑完。

用法:
    python3 tools/scripts/bench/bench_sim_trials.py
    python3 tools/scripts/bench/bench_sim_trials.py --goals "4,0,0;0,4,1.57;-4,0,3.14"
"""

import argparse
import glob
import json
import os
import subprocess
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
sys.path.insert(0, str(HERE))
import bench_common as bc  # noqa: E402

DEFAULT_GOALS = "4,0,0;0,4,1.57;-4,0,3.14;0,-4,-1.57;6,6,0.79"


def parse_goals(text):
    goals = []
    for chunk in text.split(";"):
        chunk = chunk.strip()
        if not chunk:
            continue
        values = [float(value) for value in chunk.split(",")]
        if len(values) == 2:
            values.append(0.0)
        if len(values) != 3:
            raise ValueError(f"目标格式应为 x,y[,yaw]: {chunk!r}")
        goals.append(f"{values[0]:g},{values[1]:g},{values[2]:g}")
    return goals


def build_report(trials, out_dir, args):
    lines = ["# Gazebo 逐目标独立会话导航基准", ""]
    success = sum(1 for trial in trials if trial.get("success"))
    lines.append(f"- 目标数:{len(trials)};成功 **{success}/{len(trials)}**"
                 f"({100.0 * success / max(1, len(trials)):.0f}%)")
    times = [trial["time_to_goal_sim"] for trial in trials
             if trial.get("success") and trial.get("time_to_goal_sim") is not None]
    if times:
        lines.append(f"- 到达耗时(sim):mean {sum(times) / len(times):.1f} s,"
                     f"min {min(times):.1f} s,max {max(times):.1f} s")
    rtf = [trial["rtf"] for trial in trials if trial.get("rtf")]
    cpu = [trial["system_cpu_mean"] for trial in trials if trial.get("system_cpu_mean")]
    if rtf:
        lines.append(f"- RTF:{sum(rtf) / len(rtf):.3f}(各 trial 平均)")
    if cpu:
        lines.append(f"- 整机 CPU mean:{sum(cpu) / len(cpu):.1f}%")
    lines.append(f"- 结果目录:`{out_dir}`(每个 trial 的 summary/report/launch.log 在里面)")
    lines.append("")
    rows = []
    for index, trial in enumerate(trials):
        rows.append([
            index + 1,
            f"({trial['goal'][0]:.1f}, {trial['goal'][1]:.1f}, {trial['goal'][2]:.2f})",
            "OK" if trial.get("success") else "FAIL",
            bc.fmt(trial.get("time_to_goal_sim"), " s", 1),
            bc.fmt(trial.get("time_to_goal_wall"), " s", 1),
            bc.fmt(trial.get("final_error"), " m"),
            bc.fmt(trial.get("path_length"), " m"),
            bc.fmt(trial.get("plan_latency_sim"), " s"),
            bc.fmt(trial.get("rtf")),
        ])
    lines.append(bc.md_table(["#", "目标(x,y,yaw)", "结果", "仿真耗时", "墙钟耗时",
                              "终点误差", "路径长", "规划时延", "RTF"], rows))
    lines.append("")
    return "\n".join(lines)


def main():
    parser = argparse.ArgumentParser(description=__doc__,
                                     formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("--goals", default=DEFAULT_GOALS,
                        help='目标序列 "x,y,yaw;x,y,yaw"')
    parser.add_argument("--goal-timeout", type=float, default=60.0)
    parser.add_argument("--success-tolerance", type=float, default=0.20)
    parser.add_argument("--success-yaw-tolerance", type=float, default=0.30)
    parser.add_argument("--domain-base", type=int, default=90)
    parser.add_argument("--no-octomap", action="store_true")
    parser.add_argument("--out-root", default=".bench/results")
    parser.add_argument("--tag", default="trials")
    args = parser.parse_args()

    goals = parse_goals(args.goals)
    stamp = time.strftime("%Y%m%d_%H%M%S")
    out_dir = Path(args.out_root) / f"{stamp}_simtrials_{args.tag}"
    out_dir.mkdir(parents=True, exist_ok=True)
    print(f"[trials] out dir: {out_dir}")

    trials = []
    for index, goal in enumerate(goals):
        tag = f"{args.tag}_t{index + 1}"
        log_path = out_dir / f"trial_{index + 1}.log"
        command = [
            sys.executable, str(HERE / "bench_sim.py"),
            f"--goals={goal}",
            "--goal-timeout", str(args.goal_timeout),
            "--success-tolerance", str(args.success_tolerance),
            "--success-yaw-tolerance", str(args.success_yaw_tolerance),
            "--domain", str(args.domain_base + index),
            "--out-root", args.out_root,
            "--tag", tag,
        ]
        if args.no_octomap:
            command.append("--no-octomap")
        print(f"[trials] {index + 1}/{len(goals)} goal={goal}")
        with open(log_path, "w", encoding="utf-8") as stream:
            code = subprocess.call(command, cwd=str(bc.WS), env=dict(os.environ),
                                   stdout=stream, stderr=subprocess.STDOUT)
        candidates = sorted(glob.glob(str(Path(args.out_root) / f"*_sim_{tag}")),
                            key=os.path.getmtime)
        summary = bc.load_json(Path(candidates[-1]) / "summary.json") if candidates else None
        if summary is None or not summary.get("goals"):
            print(f"[trials]   -> 失败:无 summary(exit={code}),见 {log_path}", file=sys.stderr)
            trials.append({"goal": [float(v) for v in goal.split(",")],
                           "success": False, "error": f"no summary (exit={code})"})
            continue
        result = summary["goals"][0]
        cpu = summary.get("cpu") or {}
        trials.append({
            "goal": result["goal"] if "goal" in result else [result["x"], result["y"], result["yaw"]],
            "success": bool(result.get("success")),
            "time_to_goal_sim": result.get("time_to_goal_sim"),
            "time_to_goal_wall": result.get("time_to_goal_wall"),
            "final_error": result.get("final_error"),
            "path_length": result.get("path_length"),
            "plan_latency_sim": result.get("plan_latency_sim"),
            "rtf": summary.get("rtf"),
            "system_cpu_mean": cpu.get("system_mean"),
            "run_dir": candidates[-1] if candidates else None,
        })
        print(f"[trials]   -> {'OK' if trials[-1]['success'] else 'FAIL'}, "
              f"time={trials[-1]['time_to_goal_sim']} s, err={trials[-1]['final_error']}")

    success = sum(1 for trial in trials if trial.get("success"))
    aggregate = {
        "kind": "sim-trials",
        "goals": goals,
        "success_count": success,
        "trials": trials,
        "wall_s": None,
        "started_at": time.strftime("%Y-%m-%d %H:%M:%S"),
    }
    bc.write_json(out_dir / "summary.json", aggregate)
    report = build_report(trials, out_dir, args)
    bc.write_text(out_dir / "report.md", report)
    print("\n" + report)
    return 0 if success == len(trials) else 1


if __name__ == "__main__":
    sys.exit(main())
