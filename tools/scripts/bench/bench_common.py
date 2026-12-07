#!/usr/bin/env python3
"""性能基准共享工具:进程 CPU 采样、日志/JSON 等待、进程收尾、统计与 markdown 输出。

所有 bench_* 脚本都从本文件取工具,保证指标口径一致:
  * CPU% 按 /proc/<pid>/stat 的 utime+stime 差分计算(100% = 一个满核);
  * 时延统一用 ROS/sim 时间(now - header.stamp),避免 wall 抖动;
  * 到达间隔/丢帧用 wall 时间,反映处理是否跟得上输入。
"""

import json
import os
import re
import signal
import statistics
import subprocess
import sys
import threading
import time
from pathlib import Path

WS = Path(__file__).resolve().parents[2]
CLK_TCK = os.sysconf("SC_CLK_TCK")

# 采样时归到“基础设施”的进程,报告里与导航节点分开展示
INFRA_LABELS = {"gz", "ros_gz_bridge", "parameter_bridge", "bag_play", "ros2_launch",
                "bench_probe", "ros2_cli", "ruby", "rosbridge_websocket"}


# --------------------------------------------------------------------------- env
def build_env(domain=42, extra=None):
    env = dict(os.environ)
    env["PATH"] = "/usr/bin:" + env.get("PATH", "")
    env["ROS_HOME"] = str(WS / ".ros")
    env["ROS_LOG_DIR"] = str(WS / ".ros/log")
    env["ROS_DOMAIN_ID"] = str(domain)
    env["RCUTILS_COLORIZED_OUTPUT"] = "0"
    env["PYTHONUNBUFFERED"] = "1"
    if extra:
        env.update(extra)
    return env


# --------------------------------------------------------------------------- /proc
def read_proc_stat(pid):
    with open(f"/proc/{pid}/stat", encoding="utf-8", errors="replace") as stream:
        data = stream.read()
    left = data.find("(")
    right = data.rfind(")")
    comm = data[left + 1:right]
    rest = data[right + 2:].split()
    # rest 从字段 3(state) 开始: utime=字段14 -> rest[11], stime=15 -> rest[12],
    # rss=字段24 -> rest[21]
    return comm, int(rest[11]), int(rest[12]), int(rest[21])


def read_cmdline(pid):
    try:
        with open(f"/proc/{pid}/cmdline", "rb") as stream:
            raw = stream.read()
    except OSError:
        return []
    return [token.decode("utf-8", "replace") for token in raw.split(b"\0") if token]


def child_pids(pid):
    try:
        with open(f"/proc/{pid}/task/{pid}/children", encoding="utf-8") as stream:
            return [int(token) for token in stream.read().split()]
    except OSError:
        return []


def descendants(root_pid):
    seen = set()
    stack = [root_pid]
    while stack:
        pid = stack.pop()
        if pid in seen:
            continue
        seen.add(pid)
        try:
            stack.extend(child_pids(pid))
        except OSError:
            pass
    return sorted(seen)


def proc_label(pid, comm):
    tokens = read_cmdline(pid)
    joined = " ".join(tokens)
    node = ""
    for token in tokens:
        if token.startswith("__node:="):
            node = token[len("__node:="):]
            break
    exe = os.path.basename(tokens[0]) if tokens else comm
    if node:
        return node
    if exe == "ros2" or "/ros2" in tokens[0]:
        return "ros2_launch" if "launch" in joined else "ros2_cli"
    if exe in ("python3", "python", "python3.12"):
        if "bench_probe.py" in joined:
            return "bench_probe"
        if " play " in f" {joined} " and " bag " in f" {joined} ":
            return "bag_play"
        # python 脚本:取脚本名,避免所有 python 节点混在一起
        scripts = [token for token in tokens[1:] if token.endswith(".py")]
        if scripts:
            return os.path.basename(scripts[-1])
        return exe
    if exe.startswith("gz"):
        return "gz"
    if exe in ("parameter_bridge",):
        return "ros_gz_bridge"
    return exe


def read_system_cpu():
    with open("/proc/stat", encoding="utf-8") as stream:
        parts = stream.readline().split()
    values = [int(value) for value in parts[1:]]
    idle = values[3] + (values[4] if len(values) > 4 else 0)
    total = sum(values)
    return total, idle


class ProcSampler(threading.Thread):
    """每 interval 秒采样 launch 进程树下每个节点的 CPU% 与 RSS。"""

    def __init__(self, root_pid, interval=0.5):
        super().__init__(daemon=True, name="ProcSampler")
        self.root_pid = root_pid
        self.interval = interval
        self._stop_event = threading.Event()
        self.samples = []
        self._prev = {}
        self._prev_sys = None
        self._prev_time = None

    def stop(self):
        self._stop_event.set()

    def run(self):
        while not self._stop_event.is_set():
            now = time.monotonic()
            try:
                self._sample(now)
            except Exception:  # 进程退出竞争等,采样失败不应拖垮基准
                pass
            self._stop_event.wait(self.interval)

    def _sample(self, now):
        cpu = {}
        rss = {}
        for pid in descendants(self.root_pid):
            try:
                comm, utime, stime, rss_pages = read_proc_stat(pid)
            except (OSError, IndexError, ValueError):
                continue
            label = proc_label(pid, comm)
            ticks = utime + stime
            prev = self._prev.get(pid)
            if prev is not None:
                dt = now - prev[0]
                if dt > 0:
                    cpu[label] = cpu.get(label, 0.0) + 100.0 * (ticks - prev[1]) / (CLK_TCK * dt)
            self._prev[pid] = (now, ticks)
            rss[label] = rss.get(label, 0.0) + rss_pages * 4096 / 1e6

        sys_pct = None
        try:
            total, idle = read_system_cpu()
            if self._prev_sys is not None and now > self._prev_time:
                dt = total - self._prev_sys[0]
                di = idle - self._prev_sys[1]
                if dt > 0:
                    sys_pct = 100.0 * (dt - di) / dt
            self._prev_sys = (total, idle)
            self._prev_time = now
        except OSError:
            pass

        self.samples.append({
            "t": now,
            "wall": time.time(),
            "cpu": {key: round(value, 3) for key, value in cpu.items()},
            "rss": {key: round(value, 2) for key, value in rss.items()},
            "sys": None if sys_pct is None else round(sys_pct, 2),
        })


# --------------------------------------------------------------------------- wait
def wait_until(predicate, timeout, interval=0.2, description="condition"):
    deadline = time.time() + timeout
    last_error = None
    while time.time() < deadline:
        try:
            value = predicate()
            if value:
                return value
        except Exception as error:  # noqa: BLE001 - 等待期间允许文件暂时不存在
            last_error = error
        time.sleep(interval)
    raise TimeoutError(f"timeout waiting for {description}"
                       + (f" (last error: {last_error})" if last_error else ""))


def wait_log_markers(log_path, markers, timeout, process=None):
    def ready():
        if process is not None and process.poll() is not None:
            raise RuntimeError(f"process exited early with code {process.returncode}")
        try:
            with open(log_path, encoding="utf-8", errors="replace") as stream:
                text = stream.read()
        except FileNotFoundError:
            return None
        missing = [marker for marker in markers if marker not in text]
        return True if not missing else None
    return wait_until(ready, timeout, description=f"launch markers {markers}")


def wait_probe(probe_path, predicate, timeout, description="probe"):
    def ready():
        data = load_json(probe_path)
        return data if data and predicate(data) else None
    return wait_until(ready, timeout, description=description)


def read_last_probe(probe_path):
    return load_json(probe_path)


# --------------------------------------------------------------------------- io
def load_json(path):
    try:
        with open(path, encoding="utf-8") as stream:
            return json.load(stream)
    except (FileNotFoundError, json.JSONDecodeError):
        return None


def write_json(path, payload):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    tmp = path.with_suffix(path.suffix + ".tmp")
    with open(tmp, "w", encoding="utf-8") as stream:
        json.dump(payload, stream, indent=1, ensure_ascii=False)
    os.replace(tmp, path)


def write_text(path, text):
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    with open(path, "w", encoding="utf-8") as stream:
        stream.write(text)


# --------------------------------------------------------------------------- proc control
def start_process(cmd, log_path, env, cwd=None, name=None):
    log_path = Path(log_path)
    log_path.parent.mkdir(parents=True, exist_ok=True)
    stream = open(log_path, "w", encoding="utf-8", buffering=1)
    process = subprocess.Popen(
        cmd, cwd=str(cwd or WS), env=env, stdout=stream, stderr=subprocess.STDOUT,
        start_new_session=True)
    process._bench_log = stream  # noqa: SLF001 - 收尾时关闭
    process._bench_name = name or Path(cmd[0]).name  # noqa: SLF001
    return process


def stop_process(process, timeout=25.0, label="process", printer=print):
    if process is None:
        return
    if process.poll() is not None:
        _close_log(process)
        return
    printer(f"[bench] stopping {label} (pid {process.pid}) ...")
    try:
        process.send_signal(signal.SIGINT)
    except ProcessLookupError:
        pass
    deadline = time.time() + timeout
    while time.time() < deadline:
        if process.poll() is not None:
            break
        time.sleep(0.2)
    if process.poll() is None:
        printer(f"[bench] {label} did not exit in {timeout:.0f}s, SIGKILL process group")
        try:
            os.killpg(os.getpgid(process.pid), signal.SIGKILL)
        except ProcessLookupError:
            pass
    try:
        process.wait(timeout=10)
    except subprocess.TimeoutExpired:
        pass
    _close_log(process)


def _close_log(process):
    stream = getattr(process, "_bench_log", None)
    if stream is not None:
        try:
            stream.close()
        except OSError:
            pass
        process._bench_log = None  # noqa: SLF001


# --------------------------------------------------------------------------- bag
def resolve_bag(bag_arg):
    candidate = Path(bag_arg)
    if not candidate.is_absolute():
        if (WS / candidate).exists():
            candidate = WS / candidate
        elif (WS / "bags" / candidate).exists():
            candidate = WS / "bags" / candidate
    return candidate.resolve()


def read_bag_metadata(bag_dir):
    """返回 dict: duration_s / topics{topic: count} / message_count。"""
    metadata = Path(bag_dir) / "metadata.yaml"
    info = None
    try:
        import yaml  # noqa: PLC0415 - 只有录包回放才需要 PyYAML
        with open(metadata, encoding="utf-8") as stream:
            info = yaml.safe_load(stream)["rosbag2_bagfile_information"]
    except Exception:  # noqa: BLE001 - 退化成正则解析
        text = metadata.read_text(encoding="utf-8")
        duration = re.search(r"nanoseconds:\s*(\d+)", text)
        return {"duration_s": int(duration.group(1)) / 1e9 if duration else 0.0,
                "topics": {}, "message_count": 0}
    duration = info["duration"]["nanoseconds"] / 1e9
    topics = {}
    for entry in info.get("topics_with_message_count", []):
        meta = entry.get("topic_metadata", {})
        topics[meta.get("name", "?")] = int(entry.get("message_count", 0))
    return {"duration_s": duration, "topics": topics,
            "message_count": int(info.get("message_count", 0))}


# --------------------------------------------------------------------------- stats
def stats(values, digits=3):
    values = [value for value in values if value is not None]
    if not values:
        return None
    ordered = sorted(values)
    count = len(ordered)

    def pick(ratio):
        index = min(count - 1, max(0, int(round(ratio * (count - 1)))))
        return ordered[index]

    return {
        "n": count,
        "mean": round(statistics.fmean(values), digits),
        "min": round(ordered[0], digits),
        "max": round(ordered[-1], digits),
        "p50": round(pick(0.50), digits),
        "p95": round(pick(0.95), digits),
        "p99": round(pick(0.99), digits),
    }


def window_events(events, start_wall, end_wall):
    return [event for event in events if start_wall <= event.get("w", -1) <= end_wall]


def summarize_topic(events, start_wall, end_wall, max_latency=60.0):
    selected = window_events(events, start_wall, end_wall)
    if not selected:
        return {"n": 0}
    sims = [event["s"] for event in selected if event.get("s", 0) > 0]
    walls = [event["w"] for event in selected]
    result = {
        "n": len(selected),
        "rate_sim": round((len(selected) - 1) / (sims[-1] - sims[0]), 2)
        if len(sims) > 1 and sims[-1] > sims[0] else None,
        "rate_wall": round((len(selected) - 1) / (walls[-1] - walls[0]), 2)
        if len(walls) > 1 and walls[-1] > walls[0] else None,
    }
    gaps = [cur - prev for prev, cur in zip(walls, walls[1:])]
    if gaps:
        gap_stats = stats(gaps)
        result["max_gap"] = gap_stats["max"]
        result["p95_gap"] = gap_stats["p95"]
    latencies = [event.get("l") for event in selected
                 if event.get("l") is not None and 0.0 <= event.get("l") <= max_latency]
    latency_stats = stats(latencies)
    if latency_stats:
        result["latency"] = latency_stats
    sensor_latency = [event.get("sensor_to_odom") for event in selected
                      if event.get("sensor_to_odom") is not None]
    sensor_stats = stats(sensor_latency)
    if sensor_stats:
        result["sensor_to_odom"] = sensor_stats
    for key in ("points", "length", "width", "height"):
        values = [event.get(key) for event in selected if event.get(key) is not None]
        if values:
            result[key] = stats(values)
    commands = [[event.get("vx", 0.0), event.get("vy", 0.0), event.get("wz", 0.0)]
                for event in selected if event.get("vx") is not None]
    if commands:
        norms = [(vx ** 2 + vy ** 2) ** 0.5 for vx, vy, _ in commands]
        result["vx_abs_max"] = round(max(abs(vx) for vx, _, _ in commands), 3)
        result["speed_max"] = round(max(norms), 3)
        result["wz_abs_max"] = round(max(abs(wz) for _, _, wz in commands), 3)
    return result


def summarize_cpu(samples, start_wall, end_wall):
    window = []
    for sample in samples:
        wall = sample.get("wall")
        if wall is None:
            continue
        if start_wall <= wall <= end_wall:
            window.append(sample)
    labels = {}
    systems = []
    for sample in window:
        for label, value in sample.get("cpu", {}).items():
            labels.setdefault(label, []).append(value)
        if sample.get("sys") is not None:
            systems.append(sample["sys"])
    summary = {}
    for label, values in sorted(labels.items(), key=lambda item: -statistics.fmean(item[1])):
        summary[label] = {
            "mean": round(statistics.fmean(values), 2),
            "max": round(max(values), 2),
            "p95": stats(values, 2)["p95"] if values else None,
            "n": len(values),
        }
    total_mean = round(sum(item["mean"] for item in summary.values()), 2)
    return {
        "samples": len(window),
        "window_s": round(end_wall - start_wall, 1),
        "labels": summary,
        "total_node_mean": total_mean,
        "system_mean": round(statistics.fmean(systems), 2) if systems else None,
        "system_max": round(max(systems), 2) if systems else None,
    }


# --------------------------------------------------------------------------- markdown
def md_table(headers, rows):
    lines = ["| " + " | ".join(headers) + " |",
             "|" + "|".join(["---"] * len(headers)) + "|"]
    for row in rows:
        lines.append("| " + " | ".join(str(cell) for cell in row) + " |")
    return "\n".join(lines)


def fmt(value, suffix="", digits=2):
    if value is None:
        return "—"
    if isinstance(value, (int,)):
        return f"{value}{suffix}"
    return f"{value:.{digits}f}{suffix}"


def count_log_levels(log_path):
    counts = {"ERROR": 0, "WARN": 0}
    try:
        with open(log_path, encoding="utf-8", errors="replace") as stream:
            for line in stream:
                if "[ERROR]" in line:
                    counts["ERROR"] += 1
                elif "[WARN]" in line:
                    counts["WARN"] += 1
    except FileNotFoundError:
        pass
    return counts
