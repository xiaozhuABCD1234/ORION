# 性能基准(bag 回放 / Gazebo 仿真)

两个入口共用同一套探针与口径,输出可直接对比:

| 脚本 | 场景 | 回答的问题 |
|---|---|---|
| `bench_bag.py` | 回放真实 Mid-360 rosbag,起完整 SLAM/感知/规划栈 | 真实数据下点云→里程计时延、各节点 CPU、SLAM 是否跟得上 10 Hz 雷达;回放中途注入目标,测真实地图上的规划/MPPI 响应 |
| `bench_sim.py` | Gazebo Harmonic 无头仿真 + 同一套栈,按目标序列导航 | 端到端导航成功率、单目标耗时/路径长/终点误差、规划时延、整机 CPU、Gazebo RTF |
| `bench_sim_trials.py` | 每个目标独立重启一次 Gazebo/栈(reset-per-trial) | 单目标成功率与耗时(每目标同初始状态,便于横向对比) |

## 快速开始

```bash
cd ORION
source /opt/ros/jazzy/setup.bash
source install/setup.bash

# 回放某个 bag(路径可相对仓库根或 bags/)
python3 tools/scripts/bench/bench_bag.py bags/bag_20261127_104540 --rate 1
python3 tools/scripts/bench/bench_bag.py bags/bag_20261129_152546 --playback-duration 240

# 仿真:一次会话连续跑多个目标(2026-12-02 已修 MPPI 背靠背/大转向近零输出问题)
python3 tools/scripts/bench/bench_sim.py --goals "4,0,0;0,4,1.57"

# 仿真成功率/耗时:每个目标独立会话(每目标同初始状态)
python3 tools/scripts/bench/bench_sim_trials.py --goals "4,0,0;8,0,0;0,4,1.57;0,-4,-1.57"
```

结果写到 `.bench/results/<时间戳>_<场景>/`:

- `summary.json`:全部原始摘要(话题、CPU、每目标结果、检查项)
- `report.md`:可直接贴进 PR/文档的 markdown 报告
- `launch.log` / `probe.log` / `play.log`:节点日志,便于定位异常

跑完脚本会把 `report.md` 打到 stdout。

## 指标口径

- **时延**:`ROS(sim) now - header.stamp`。回放时 sim 时间由 `ros2 bag play --clock`
  驱动,等于 bag 时间轴,因此反映"算法处理一帧要多久",与机器快慢无关;仿真时
  sim 时间 ≈ 墙钟 × RTF。
- **传感器→里程计**:`/aft_mapped_to_init.header.stamp - 最近一帧 /livox/lidar 的 stamp`。
  正常应在几十毫秒内(点云帧尾到里程计发布)。
- **CPU%**:`/proc/<pid>/stat` 的 utime+stime 差分,单核满载 = 100%;
  节点树按 `ros2 launch` 子进程递归采集,按节点名/可执行名归类;`ros2 bag play`、
  Gazebo、ros_gz_bridge 单独列出,不混进导航节点。
- **RTF**:真值时间 / 墙钟时间。回放场景应 ≈ `--rate`;仿真场景是 Gazebo 的实时率。
- **丢帧/卡顿**:同一话题相邻消息的墙钟间隔最大值(`max_gap`)。
- **规划时延**:目标注入时的 sim 时间 → 第一帧 `/planner/path` 的 sim 时间戳。
- **仿真成功判定**：收到当前目标的 `/planner/reached_goal` 回执后，实测位置误差和航向误差都在容差内。
  统计有效轨迹时只计包含至少两个轨迹点的消息。

## 参数

### bench_bag.py

| 参数 | 默认 | 说明 |
|---|---|---|
| `bag` | 必填 | bag 目录 |
| `--rate` | 1.0 | 回放倍速;>1 用来压测余量 |
| `--start-offset` / `--playback-duration` | 0 | 截取 bag 片段(秒,bag 时间) |
| `--warmup` | 8 | 统计窗口前的预热秒数(丢弃初始化) |
| `--goal` / `--no-goal` | 开 | 回放中注入目标,测规划/MPPI |
| `--goal-after` | 30 | 回放开始后多少秒注入目标 |
| `--goal-distance` | 3.0 | 目标放在当前位姿前方多远 |
| `--no-octomap` | 关 | 关闭 octomap_server(降 CPU 对比用) |
| `--domain` | 42 | ROS_DOMAIN_ID,避免和在线节点串台 |

### bench_sim.py

| 参数 | 默认 | 说明 |
|---|---|---|
| `--goals` | 见上 | `"x,y,yaw;..."` 目标序列(地图系) |
| `--goal-timeout` | 75 | 单目标墙钟超时 |
| `--success-tolerance` | 0.20 | 允许的位置误差(m) |
| `--success-yaw-tolerance` | 0.30 | 允许的最短航向误差(rad) |
| `--warmup` | 3 | 首个目标前的建图预热 |
| `--no-octomap` | 关 | 关闭 octomap_server |
| `--domain` | 43 | ROS_DOMAIN_ID |

## 已知限制

- 仿真链路依赖 `src/sim/config/gz_bridge.yaml` 中的 `/odom` 桥接。里程计失效时，MPPI 会停车并在
  `/planner/local_status` 上报告等待原因。
- `bench_sim.py` 一次会话连续跑多目标;需要逐目标可比的统计时用 `bench_sim_trials.py`
  (每个目标独立重启,初始状态相同)。
- 同一台机器请串行跑,两个基准同时跑会让 CPU/RTF 失真。

## 注意事项

- 脚本自己起 `ros2 launch`、探针和回放,不需要预先开栈;退出时统一 SIGINT 收尾。
- 统计窗口只覆盖回放/导航阶段,启动初始化和收尾不计入 CPU/时延。
- bag 回放用 `use_sim_time:=true`,launch 里已关闭 rviz/foxglove/rosbridge/nav_web,
  避免 UI/网络开销污染指标;需要看可视化时自行加 `--launch-arg console:=true`。
- 仿真脚本默认 `sim_headless:=true`;要 GUI 可改 `--launch-arg sim_headless:=false`
  (会引入渲染开销,指标不再可比)。
- 同一台机器请串行跑,两个基准同时跑会让 CPU/RTF 失真。
