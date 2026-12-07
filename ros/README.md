# ROS 2 工作区

源码位于 `ros/src/`，纯算法位于仓库根的 `modules/`。依赖安装、构建入口、开机自启、
systemd 单元与运行包装脚本统一由 `remote/` 管理，见 [部署说明](../remote/README.md)。
浏览器 demo 在 `clients/web/`，不属于核心发布包。

以下命令均在仓库根执行：

```bash
just deploy deps --check   # 检查 ROS/GTSAM/Node 等依赖
just build                 # colcon，源码在 ros/src
just build-bazel           # Bazel，默认 x86_64
just deploy web-build      # 构建 clients/web 下的 demo 产物
```

C++ 后端的构建、接口与传输协议见 [Web 上位机说明](src/nav_web/README.md)。
本地联调：终端 1 跑 `just backend`（后端 127.0.0.1:18091），终端 2 在
`clients/web` 下跑 `npm run dev`（浏览器访问 5173）。

## 默认机器人模型

`robot_model.launch.py` 默认发布 DeepRobotics 官方 M20 URDF 和网格；默认足迹与站立高度
采用 `bringup/config/m20.example.yaml` 中的 M20 尺寸。官方模型许可和 ORION 坐标系适配说明见
[`src/robot_model/urdf/m20/MODEL_NOTICE.md`](src/robot_model/urdf/m20/MODEL_NOTICE.md)。
兼容旧差速底盘时可用 `model:=warehouse_agv`。M20 默认用 `joint_state_publisher` 显示静态站立姿态；
接入真实关节状态后，可关闭默认关节状态发布。

## 上位机运行模式

网页控制台提供“建图模式 / 导航模式”切换。建图模式保留 SLAM 和人工遥控，取消并屏蔽自主导航；导航模式启用规划和底盘轨迹控制。切换模式不会重启 SLAM。

导航模式要求全局地图、机器人轮廓、局部代价图、定位和里程计已就绪，SDK 底盘还需取得速度控制权。
网页会显示当前缺少的条件。璇玑真机可用 `just astrall profile=<标定配置.yaml>`，M20 可用
`just m20 profile=<外接 MID-360 标定配置.yaml>`。网页初始为建图模式，切换到导航后可下发目标和任务。
任务收到对应目标的 MPPI 到达回执后才进入下一航点。默认容差为 0.20 m 和 0.30 rad。

导航页面通过 WebSocket 接收变化的状态，500×500 米地图使用按视野加载的多级 PNG 分块和内容缓存。

地图管理针对网页保存的 2D 占据栅格（`PCD/web/*.yaml` + `*.pgm`），支持命名保存、列表、预览、下载、重命名和删除。它管理地图文件，不会热切换 SLAM 或先验点云定位所用的地图。

“清空在线 2D 地图”调用 `/occupancy_map_2d/clear`，只重置当前 2D 占据栅格；传感器继续运行后地图会重新累积。它不会清除 Point-LIO/后端点云地图或已保存地图文件。

## 性能基准(bag 回放 / Gazebo 仿真)

重构后的全栈提供两条可复现的性能基准,输出逐节点 CPU、话题频率/时延、回放 RTF 与仿真导航结果:

```bash
# 回放真实 Mid-360 bag(关闭目标注入)
just bench-bag bags/bag_20261127_104540 --no-goal

# 回放中注入目标,测真实地图上的规划/MPPI 响应
just bench-bag bags/bag_20261127_104540 --playback-duration 60 --goal-after 25

# Gazebo 无头仿真导航(目标序列:地图系 x,y,yaw,分号分隔)
just bench-sim --goals "1.5,0,0;0,1.5,1.57"
```

结果写在 `.bench/results/<时间戳>_<场景>/`(已 gitignore),内含 `summary.json`、`report.md`
和节点日志。脚本与指标口径见 `tools/scripts/bench/README.md`。

### 绕楼道路仿真

`perimeter_road` 场景包含底部转角和约 13 米长的东侧直道，直道宽 3.2 米，中心线为 `x=6.6`。
机器人从 `(0, 0)` 出发，目标在建筑北侧，便于复现内弯切角和长直段贴边。

```bash
just bench-sim --launch-arg sim_world:=perimeter_road --goals 2.5,19.2,3.14 --no-octomap
```

### PCD 布局几何仿真

`pcd_layout` 按 152546 点云中可辨认的建筑、道路边界和树列，用 Gazebo 原生箱体、圆柱和球体搭建近似场景。它不加载 PCD、网格或体素文件；仿真雷达直接扫描这些几何碰撞体。坐标沿用 PCD 的 XY 朝向，机器人从东侧绕行道起步，适合复现沿建筑外侧的规划。

```bash
just sim-only world:=pcd_layout
# 全栈导航：
just sim sim_world:=pcd_layout
```

场景定义和可重复生成脚本分别在 `src/sim/world/pcd_layout.sdf` 与
`src/sim/scripts/generate_pcd_layout.py`。这是一份人工几何近似，建筑尺寸、树木位置和路面细节可直接编辑。

### 从整份 PCD 生成体素仿真

转换器接收 `binary` 或 `ascii` PCD，按原坐标生成 Gazebo 可碰撞网格和 Mid‑360 可扫描体素。
`--spawn` 指定车体底面在 PCD 坐标中的 `x y z yaw`，位置单位为米，航向单位为弧度。
输出目录需要是新目录。下例使用 152546 的高密度点云。

```bash
/usr/bin/python3 ros/src/sim/scripts/pcd_to_world.py PCD/backend_map_bag152546_d.pcd \
  .bench/pcd_sim/bag152546 --resolution 0.25 --spawn 2.375 -0.625 -0.47 0
just sim-only world_file:=.bench/pcd_sim/bag152546/world.sdf
```

`sim-only` 配方已 `cd` 仓库根并 source ROS 与 `install/setup.bash`，路径按仓库根解析，
不需要再写 `source` 和 `$PWD`；其余参数原样转发给 `sim.launch.py`（如 `world:=perimeter_road`、
`headless:=true`）。`just sim`（全栈）用 `sim_world_file` 传入同一个文件，其配方已带
`sim:=true use_sim_time:=true use_driver:=false`。点云缺失处保留空区，路面和障碍物精度取决于扫描密度和体素尺寸。

## 室内建图回放

```bash
just replay bag=bags/bag_20261129_152546 rate=2 relocalization:=false backend_save:=true \
  floor_filter:=true wall_align:=true wall_align_wait_sec:=30 \
  backend_pcd_path:=PCD/indoor_map.pcd
```

墙面对齐按雷达时间戳等待墙面证据，默认窗口为 4 秒。启用先验地图重定位时沿用先验地图坐标。
地板虚点过滤默认使用 `multiview`，用 `floor_filter_mode:=local` 可以切换到局部地面模型。
回放进程正常退出时，后端保存回环校正后的点云。

## 使用指定先验地图定位

Point-LIO 的 `mapping.gravity_align` 和 `gravity_align` 启动参数默认开启。启动时保持设备静止，让 IMU 估计重力；`mapping.start_in_aggressive_motion: false` 保留自动初始化。

将同一坐标系下的定位 PCD 和占据图 YAML/PGM 放到 `PCD/`。默认文件为 `backend_map.pcd` 和
`map_loops_cropped_1.yaml`，可用 `pcd`、`map_yaml` 指定其他文件：

```bash
ros2 launch bringup prior_map.launch.py map_dir:=$PWD/PCD
```

PCD 用于全局重定位，PGM/YAML 发布到 `/occupancy_map_2d/map`。需要三维占据图时，传入
`octomap:=<文件.bt>`。此配置关闭在线占据图发布和 PCD 自动写回。地图服务器需安装
`ros-jazzy-nav2-map-server` 和 `ros-jazzy-nav2-lifecycle-manager`。

后端应用重定位校正后才发布导航使用的 `map` TF。日志会依次出现 `relocalization confirmed` 和
`applied prior map relocalization correction`。里程计跳变导致后端重置时，可用 `/relocalization/trigger`
重新触发配准。

真机可走 **nav2 MPPI + Astrall 或 DEEP Robotics M20 底盘驱动链**：

```text
planner_node(全局路径) -> local_planner_nav2(nav2 MPPI, TwistStamped /cmd_vel_nav)
  + 遥控(/cmd_vel, nav_web 直发)
  -> astrall_cmd_vel_mux(导航/遥控/急停/导航使能仲裁)
  -> astrall_bridge -> SDK AstrallMove(vx,vy,vyaw)
```

M20 链路：

```text
planner -> nav2 MPPI (/cmd_vel_nav) + Web 遥控 (/cmd_vel)
  -> m20_cmd_vel_mux (遥控/导航/急停仲裁)
  -> m20_bridge (速度限幅/超时/使能/急停)
  -> /rl_deploy/cmd_vel + /rl_deploy/command_state
```

不方便在机器人上编译厂商 `sdk_deploy` 时，用 `just m20 m20_backend:=native` 走原生接口：
`m20_native_bridge` 直接把速度发到机器人自带的 DrDDS 话题 `/NAV_CMD`（`drdds/msg/NavCmd`，
20 Hz），用 `/MOTION_STATE` 切换站立/RL 控制，并订阅 `/HES_STATUS` 做硬急停联锁。`drdds`
消息包按官方接口文档重建，使能前会检查 `/NAV_CMD` 是否真有订阅者、`/MOTION_INFO` 是否新鲜，
可用 `ros2 topic info /NAV_CMD -v` 复核。该路径仅在机器人导航模式下生效，默认限速比 SDK 路更低
（0.10 / 0.08 / 0.06 m/s、0.12 rad/s），需在空场逐轴放开。

`local_planner_nav2` 位于 `nav2_mppi_planner` 包（nav2 Costmap2DROS + ESDF Layer + InflationLayer +
足印碰撞），同时继续发布 `robot_control/LocalTrajectory` 供网页显示；它不再经过差速的
`control_node`，可直接输出机体系 vx/vy/wz。Astrall 是**轮足四足机器狗**，SDK 只提供机体系速度，
没有轮关节/轮式运动学；M20 通过厂商 `m20_sdk_deploy` 的 ROS 2 接口接收速度。
Astrall 需带厂商 SDK 构建 `astrall_hardware`；
M20 需将厂商 SDK 的 `RemoteCommandType` 设为 `kRos2` 并启动 `rl_deploy`。M20 操作顺序、
速度限制和 DDS 配置见 [`src/m20_hardware/README.md`](src/m20_hardware/README.md)。

`just m20` 当前复用 MID-360 / Point-LIO 感知管线，要求 M20 另外安装已标定的 MID-360 profile。
M20 内置 `/LIDAR/POINTS`、`/IMU`、`/ODOM` 尚未接入 ORION 建图定位链；点云时间字段和坐标
外参需要针对实际固件和机型确认后才能替代 MID-360 输入。

只跑定位/规划时可加 `astrall_driver:=false`。`just sim` 使用差速 MPPI，`control_node` 对
`/cmd_vel_nav` 的速度指令限幅并仲裁，然后经 `/cmd_vel` 发给 Gazebo。仿真默认用 4.0 m 局部地面
拟合半径，可用 `costmap_ground_radius` 覆盖。真机继续使用 MID-360 配置中的半径。

目标机网页和规划/控制由独立服务运行时，使用 `console:=false planner:=false robot_control:=false`，避免重复启动。

## Git 规约

克隆后执行 `just hooks` 启用 `.githooks/`
中的分支名、提交信息与文件大小校验。分支命名、提交格式与产物边界见
[docs/git-conventions.md](docs/git-conventions.md)。
