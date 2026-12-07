# nav2_mppi_planner

基于 **nav2_mppi_controller 的 MPPI 核心**（`mppi::Optimizer` + Omni 或 DiffDrive 运动模型 + nav2 critics +
nav2 `Costmap2DROS`/`InflationLayer`）的局部规划器，用于替换 `planner` 包里自研的
`local_planner_node` + `mppi.cpp`。

- 输入：全局路径（map 系）、局部障碍栅格或 ESDF 图像/元数据、TF `map -> base_footprint`、里程计、
  可选 `/robot_profile`。
- 输出：
  1. `geometry_msgs/msg/TwistStamped` → bringup 配置的 `/cmd_vel_nav`（机体系）；
  2. `robot_control/msg/LocalTrajectory` → `/planner/local_trajectory`（nav_web 与降级链路继续用，
     字段语义与旧节点完全一致：`poses[i].theta` 为轨迹切线方向，`linear_velocity[i]` 为逐点速度）；
  3. `visualization_msgs/msg/MarkerArray` → `/planner/local_markers`（可选）。

## 切换局部避障模式

在 `slam.launch.py`、`astrall_navigation.launch.py`、`prior_map.launch.py`
或独立的 `local_planner.launch.py` 启动时传入 `local_obstacle_mode`，切换需重启。

| 模式 | 输入与评分 |
|---|---|
| `obstacle_grid`（默认） | 直接订阅 `/costmap_2d/obstacle_grid`，使用 Nav2 膨胀层和标准 `ObstaclesCritic`。Bringup 只启动全局 ESDF。 |
| `esdf_clearance` | 订阅局部 ESDF 图像与元数据。Nav2 仍做膨胀和足迹碰撞检查，软排斥由 `EsdfClearanceCritic` 按足迹边界的采样净空评分。 |

例如 `just slam local_obstacle_mode:=esdf_clearance`。ESDF 模式的目标净空、权重和终点附近
缩放系数可在 `config/local_planner.yaml` 的 `mppi.EsdfClearanceCritic` 中调整。
两种模式均可在 RViz2 用 Map 显示订阅 `/local_costmap/costmap`。

## 真机 MPPI 配置

`just astrall` 和 Astrall 先验地图导航加载 `config/mppi_astrall.yaml`。`just m20` 默认走
M20 原生 `/NAV_CMD`，加载 `config/mppi_m20.yaml`，沿用官方标准·楼梯步态（`0x1003`）的速度上限。
M20 进入导航模式后会重置步态，应在静止时切到 `0x1003`。`m20_backend:=sdk` 对应
`config/mppi_m20_sdk.yaml`。各配置可独立覆盖运动模型、速度、加速度、采样和 critic 参数，
省略项继承 `config/local_planner.yaml`。仿真默认使用公共配置。

## 包结构

```
nav2_mppi_planner/
├── plugins.xml / critics.xml        # costmap 图层和 MPPI critic 注册
├── include/nav2_mppi_planner/
│   ├── esdf_costmap.hpp              # 纯函数：世界坐标→ESDF 栅格、距离→costmap cost
│   ├── esdf_layer.hpp                # nav2_costmap_2d Layer 插件
│   ├── goal_checker.hpp              # nav2_core::GoalChecker 实现
│   ├── trajectory_utils.hpp          # 路径 yaw 填充、轨迹→LocalTrajectory、Twist 工具
│   └── local_planner_node.hpp        # 节点声明
├── src/{esdf_layer.cpp, goal_checker.cpp, trajectory_utils.cpp,
│        esdf_clearance_critic.cpp, local_planner_node.cpp, main.cpp}
├── config/local_planner.yaml         # 节点 + MPPI/critics 参数
├── config/costmap.yaml               # 内嵌 Costmap2DROS 参数（/local_costmap/local_costmap）
├── launch/local_planner.launch.py    # 生产 launch（TF/障碍输入/路径由外部提供）
├── launch/local_planner_demo.launch.py
├── scripts/demo_esdf_path_publisher.py   # demo：合成路径 + 局部障碍输入
├── scripts/demo_kinematic_sim.py         # demo：积分 /cmd_vel，发 TF + /odom（闭环）
├── test/{test_esdf_costmap,test_trajectory_utils,test_goal_checker}.cpp
└── README.md
```

## 关键设计

### 1. EsdfLayer（自定义 nav2 costmap 插件）

`nav2_mppi_planner::EsdfLayer` 由 pluginlib 注册为 `nav2_costmap_2d::Layer`（pluginlib
category = `nav2_costmap_2d`）：

- `local_planner_nav2` 订阅所选输入，并将同一帧交给图层。
- `updateBounds()` 把更新范围扩到整个滚动窗口；`updateCosts()` 每周期遍历窗口：
  - 障碍栅格值达到 65，或 ESDF 距离 `<= lethal_distance` → `LETHAL_OBSTACLE`(254)；
  - 已知且更远 → 不写（`LayeredCostmap` 每周期先把窗口 reset 成默认值 0）；
  - 窗口外按 `outside_window_policy`：`free`(默认，等价旧实现) / `lethal` / `unknown`(255)；
  - 收到第一帧前**不写任何东西**（保持默认 0/unknown），同时 `isCurrent()=false` 让规划器输出零速。
- 膨胀交给紧随其后的标准 `InflationLayer`，`ObstaclesCritic.consider_footprint=true` 依赖它：
  `inflation_radius >= 足印外接圆半径`（默认 0.65 m ≥ Astrall 狗足迹 1.10 m × 0.70 m 的外接圆
  0.65 m），否则 nav2 会告警并退化为只用中心点检查。
- 图层用源观测时间判断帧是否过期（`esdf_layer.esdf_timeout`）。规划器同时检查接收间隔
  （`runtime.obstacle_timeout`）。重发或衰减更新不会刷新源观测时间。

### 2. Optimizer 接入

`mppi::Optimizer::initialize(parent, "mppi", costmap_ros, parameters_handler)`，因此：

- 参数前缀 `mppi.`，critic 参数前缀 `mppi.<CriticName>.`；
- **必须**满足 `1/controller_frequency == mppi.model_dt`（默认 20 Hz ↔ 0.05 s），否则
  `Optimizer::setOffset()` 抛 `Controller period more then model dt`（本节点捕获后打印 ERROR 并
  持续发零速，不崩溃）；
- `evalControl(robot_pose, robot_speed, plan, goal, goal_checker)` 有计划地加锁：参数锁 +
  `Costmap2D::mutex`，与 nav2 `MPPIController::computeVelocityCommands` 的加锁顺序一致；
- 计划路径必须与 robot_pose 同坐标系（map），节点不做内部 TF 变换（`frames.world` 与 costmap
  `global_frame` 不一致时拒绝启动）；
- 全部 rollout 碰撞时抛 `nav2_core::NoValidControl` → 捕获后发零速 + 空 LocalTrajectory；
- 轨迹可视化在 `evalControl` 之后再取 `getOptimizedTrajectory()`（`{time_steps,3}` 的 map 系
  x/y/yaw，与 nav2 官方 visualize 顺序一致），差分成逐点线速度/角速度后填
  `LocalTrajectory`。

### 3. Costmap 生命周期（不需要 lifecycle_manager）

复刻 `nav2_controller::ControllerServer` 的做法：
`Costmap2DROS("local_costmap", get_namespace(), "local_costmap", use_sim_time)` →
`configure()` → 起 `nav2_util::NodeThread` 跑 costmap 节点（TF listener/地图线程）→
控制定时器检测到 TF 后调用 `activate()`，激活成功后初始化 Optimizer 和 GoalChecker。正常退出时，
控制器先清理内嵌 costmap，再关闭 ROS 上下文。

`costmap.yaml` 的参数节是 `/local_costmap/local_costmap`，作为单独的 params file
传给同一进程；节点名/命名空间变化的集成场景需要同步改这个 key。

### 4. GoalChecker

`nav2_mppi_planner::GoalChecker` 实现 `nav2_core::GoalChecker`（不是 pluginlib 插件，节点内直接
持有）。默认以原目标位姿验收，位置误差 ≤ 0.20 m，航向误差 ≤ 0.30 rad。到达后发布零速、空轨迹
和 `/planner/reached_goal` 回执。DiffDrive 面对大角度换向时，会先以固定的中间朝向运行 MPPI，沿用
原有障碍物评分，再继续跟踪原路径。

### 5. 安全门控

每个控制周期先检查障碍观测、TF、代价图与里程计的新鲜度，再检查路径和目标。缺少有效输入或
可行控制时，发布零速和空轨迹。Web 通过 `/planner/local_status` 读取就绪状态及等待原因。

## 话题

| 方向 | 话题 | 类型 | QoS | 说明 |
|---|---|---|---|---|
| 订阅 | `/planner/path` | `nav_msgs/Path` | transient_local, reliable | map 系全局路径；空路径/换目标会 reset |
| 订阅 | `/costmap_2d/obstacle_grid` | `nav_msgs/OccupancyGrid` | transient_local, reliable | `obstacle_grid` 模式使用未膨胀栅格 |
| 订阅 | `/esdf/local/distance` | `sensor_msgs/Image`（32FC1） | transient_local, reliable | 行优先，行 0 = y 最小；与 esdf 包/旧 planning 约定一致 |
| 订阅 | `/esdf/local/meta` | `nav_msgs/MapMetaData` | transient_local | 与 image 同 stamp 配对（image 先到会缓存） |
| 订阅 | `/odom` | `nav_msgs/Odometry` | SensorDataQoS | 仿真用 `/odom`，真机用 `/aft_mapped_to_init`。里程计超时则停车 |
| 订阅 | `/robot_profile` | `robot_model/RobotProfile` | transient_local | 动态更新 costmap footprint + 速度上限 |
| 发布 | `/cmd_vel_nav` | `geometry_msgs/TwistStamped` | reliable depth 1 | bringup 的机体系速度，独立 demo 使用 `/cmd_vel` |
| 发布 | `/planner/local_trajectory` | `robot_control/LocalTrajectory` | reliable depth 1 | 与旧节点字段/语义一致；无效时 poses/velocity 为空 |
| 发布 | `/planner/local_markers` | `visualization_msgs/MarkerArray` | reliable depth 1 | 最优轨迹线 + 目标点；无效时 DELETEALL |
| 发布 | `/planner/local_status` | `std_msgs/String` | transient_local, reliable | 就绪时为 `ready`，其余为等待原因 |
| 发布 | `/planner/reached_goal` | `geometry_msgs/PoseStamped` | transient_local, reliable | 复用目标时间戳和原目标位姿 |

> ⚠️ `/cmd_vel` 类型是 `TwistStamped`，而现有 `robot_control` 发布的是 `Twist`。二者不能同时接同
> 一底盘；集成时必须二选一（见“bringup 集成”）。

## 主要参数（完整见 `config/local_planner.yaml`）

| 参数 | 默认 | 说明 |
|---|---|---|
| `controller_frequency` | 20.0 | 控制频率；必须 = 1/`mppi.model_dt` |
| `frames.world` / `frames.robot` | `map` / `base_footprint` | 必须与 costmap `global_frame`/`robot_base_frame` 一致 |
| `runtime.obstacle_timeout` | 0.50 | 障碍输入接收超时 → 零速 |
| `runtime.odom_timeout` | 0.50 | 里程计超时 → 零速 |
| `runtime.path_tail_length` | 8.0 | 传给 MPPI 的路径截断长度（m） |
| `runtime.goal_change_threshold` | 0.25 | 兼容旧路径发布者的位置变化阈值，目标时间戳或朝向变化也会重置控制序列 |
| `goal_checker.*` | 见 yaml | `xy_goal_tolerance=0.20`，`yaw_goal_tolerance=0.30`，`stateful=false` |
| `profile.apply_footprint` / `apply_speed_limits` | true | 用 `/robot_profile` 更新 costmap 足印/限速 |
| `mppi.motion_model` | `Omni` | SDK 底盘使用 Omni，Gazebo 差速底盘使用 DiffDrive |
| `mppi.model_dt` / `time_steps` / `batch_size` | 0.05 / 40 / 400 | 2 s 时域，400 采样 |
| `mppi.vx_max` / `vx_min` | 0.80 / 0.0 | `vx_min=0` 保留旧实现“不倒车” |
| `mppi.vy_max` / `wz_max` | 0.50 / 1.20 | 横移/角速度上限 |
| `mppi.ax_max` / `ay_max` / `az_max` | 0.80 / 0.80 / 2.0 | 加速度约束（决定首拍速度爬升） |
| `mppi.temperature` / `gamma` | 0.30 / 0.015 | 采样温度/控制序列平滑 |
| `mppi.vx_std` / `vy_std` / `wz_std` | 0.20 / 0.20 / 0.35 | 噪声标准差（真机需重标） |
| `mppi.critics` | 9 个 | 见下表 |
| `vx_max` / `vy_max` / `vx_min`（顶层） | 0.80 / 0.50 / 0.0 | **nav2 怪癖**：ConstraintCritic/PathAngleCritic 读父节点参数，必须与 `mppi.*` 同步 |

### critic 配置（`mppi.critics`）

| critic | 权重 | 旧实现对应 |
|---|---|---|
| `ConstraintCritic` | 4.0 | `w_constraint=3.0` |
| `GoalCritic` | 5.0 | `w_goal=1.6` |
| `GoalAngleCritic` | 3.0 | `w_heading=0.35`（新：终点朝向） |
| `PathAlignCritic` | 10.0 | `w_path=1.0`（`use_path_orientations=true`，offset 10） |
| `PathFollowCritic` | 10.0 | `w_path=1.0`（offset 5，决定巡航速度） |
| `PathAngleCritic` | 2.0 | `w_heading`（mode 0 = 前进偏好） |
| `ObstaclesCritic` | 1.0 | `w_obstacle=0.9`；内部 `critical_weight=20`/`repulsion_weight=1.5`、`consider_footprint=true` |
| `PreferForwardCritic` | 0.05 | `w_prefer_forward=0.05` |
| `TwirlingCritic` | 1.0 | 新增：抑制 Omni 原地/缓慢自旋（不抑制正常转向） |

权重是按旧 `planner/config/planner.yaml` + nav2 默认量级做的首轮折算，**不是真机最终值**。

### costmap 关键参数（`config/costmap.yaml`）

`global_frame=map`、`rolling_window=true`、`10 m × 10 m @ 0.05 m`、`update_frequency=20 Hz`、
`publish_frequency=1.0`、`track_unknown_space=false`、`plugins=[esdf_layer, inflation_layer]`、
`esdf_layer.lethal_distance=0.03`、`inflation_radius=0.65`、`cost_scaling_factor=3.5`。
`lethal_distance` 只负责“把 ESDF 里的真实致命格还原成 LETHAL”，**不应该**拿它当安全距离：
它会把每个障碍物无差别加厚一圈，室内 0.9 m 门洞 / 室外灌木夹道会被这条虚拟厚度提前封死；
安全距离交给 `inflation_radius`（势场排斥）+ `ObstaclesCritic` 的足印碰撞检测。
默认足印取 `robot_model/config/robot.yaml`（`[[0.17,-0.22],[0.17,0.22],[-0.33,0.22],[-0.33,-0.22]]`，
非空足印是 `ObstaclesCritic.consider_footprint` 的硬性前提）。

## 构建 / 测试

```bash
cd /path/to/ORION
export PATH=/usr/bin:$PATH           # 避免 ~/.local/bin/python3.12 缺 catkin_pkg
source /opt/ros/jazzy/setup.bash
source install/setup.bash
colcon build --packages-select nav2_mppi_planner \
  --build-base build-agent/mppi --install-base install-agent/mppi \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DPython3_EXECUTABLE=/usr/bin/python3
source install-agent/mppi/setup.bash
colcon test --packages-select nav2_mppi_planner \
  --build-base build-agent/mppi --install-base install-agent/mppi \
  --event-handlers console_direct+ --ctest-args -LE lint
colcon test-result --test-result-base build-agent/mppi --verbose
```

单元测试（无 ROS 图依赖，gtest）：
- `test_esdf_costmap`：世界→栅格映射、半开栅格边界、`distance<=lethal` 阈值（等于临界值、
  负距离、NaN）、窗口外三种策略、空/损坏栅格。
- `test_trajectory_utils`：路径 yaw 填充（直线/转弯/末点方向/重复点）、
  `LocalTrajectory` 逐点线速度/角速度、退化/空轨迹、Twist 限幅与 NaN 清零。
- `test_goal_checker`：默认 0.2 m 容差、可配置 xy/yaw 容差、最短角差跨 ±π、stateful 锁存/复位、
  `getTolerances()`。

## 可运行 demo（闭环）

```bash
cd /path/to/ORION
export PATH=/usr/bin:$PATH ROS_LOG_DIR=$PWD/build-agent/roslog ROS_HOME=$PWD/build-agent/roshome
source /opt/ros/jazzy/setup.bash
source install/setup.bash && source install-agent/mppi/setup.bash
# 若与其它 ROS 图隔离，可加 ROS_DOMAIN_ID=77
ros2 launch nav2_mppi_planner local_planner_demo.launch.py
# 另开终端（相同环境）：
ros2 topic echo /cmd_vel geometry_msgs/msg/TwistStamped
ros2 topic echo /planner/local_trajectory robot_control/msg/LocalTrajectory --once
ros2 topic hz /cmd_vel
```

demo 组成：运动学仿真（积分 `/cmd_vel`，50 Hz 发 TF、10 Hz 发 `/odom`）+ 3 m 直线全局路径 +
6 m×6 m 合成 ESDF（3 个路径旁障碍物）+ 本规划器。实测（8 s 采样）：`/cmd_vel` 161 条样本全部
有限，峰值 `vx=0.697 m/s`（`vy=0.015`，`wz=-0.013`），40 点 `LocalTrajectory` 逐点线速度
0.65 m/s、角速度 -0.03 rad/s，约 6.3 s 到达 3 m 终点，随后 `/cmd_vel` 全零、yaw 保持在 0 附近。

## 与旧实现的差异

| 维度 | 旧 `planner/local_planner_node` | 新 `local_planner_nav2` |
|---|---|---|
| 运动学 | 单轨/差速（只有 vx、wz） | Omni：`vx` + `vy` + `wz`，可横移 |
| 优化器 | 自研 400×40 MPPI，10 次迭代 | nav2 `mppi::Optimizer`，400×40，1 次迭代（nav2 默认） |
| 代价 | 路径/目标/障碍/航向 5 项 + 硬约束 | nav2 critics 9 项（含 `PathAlign/PathFollow/GoalAngle/Twirling`） |
| 障碍来源 | 自己的 `DistanceField`，只看中心点（`sample_step=0.05` 圆盘） | nav2 `Costmap2DROS`：ESDF 层 → `InflationLayer` → `ObstaclesCritic`（可做足印碰撞） |
| 输出 | 只有 `LocalTrajectory` | `TwistStamped /cmd_vel` + 同一 `LocalTrajectory` + MarkerArray |
| 目标朝向 | 无 | `GoalAngleCritic` 使用路径末端相邻点 yaw |
| 目标判定 | 距离阈值 0.2 m | `GoalChecker`（位置 0.2 m；朝向可选） |
| 失败行为 | 无可行 rollout → 空轨迹 | 同左 + `/cmd_vel` 零速；缺 ESDF/TF/costmap 同样零速 |

### 与下游接口兼容性

- `/planner/local_trajectory`：类型/字段/语义不变（`poses[i].theta`=轨迹切线方向，
  `linear_velocity[i]`=逐点线速度，`angular_velocity[i]`=逐点角速度），nav_web 与
  `robot_control` 的现有解析逻辑可直接用；无效时数组为空（旧实现同样靠空数组/超时降级）。
- `/cmd_vel`：**类型不兼容**（TwistStamped vs robot_control 的 Twist）。见下节。
- `/planner/local_markers`：命名空间/语义变化（新：最优轨迹 + 目标点），可视化工具需要允许替换。

## bringup 集成步骤（给 Lead）

1. **替换局部规划节点**：`planner/launch/planner.launch.py` 里的 `local_planner_node`
   （name=`local_planner`）换成
   `Node(package='nav2_mppi_planner', executable='local_planner_nav2', name='local_planner_nav2',
   parameters=[<安装目录>/config/local_planner.yaml, <安装目录>/config/costmap.yaml,
   {'use_sim_time': ...}])`，并删掉/停用旧 MPPI 参数（`mppi.*` 同名参数由新 yaml 覆盖）。
   `costmap.yaml` 也要传给节点，内嵌 costmap 节点才能拿到参数。
2. **底盘速度**：bringup 将 MPPI 的 `TwistStamped` 发到 `/cmd_vel_nav`。SDK 底盘由速度仲裁器接收，
   Gazebo 由 `robot_control` 的 `velocity` 模式转为 `/cmd_vel` 上的 `Twist`。
   `runtime.publish_cmd_vel: false` 时只发布下游可消费的 `LocalTrajectory`。
3. **odom 话题**：Gazebo 使用 `/odom`，Point-LIO 真机使用 `/aft_mapped_to_init`
   （`child_frame_id=body`）。局部规划在里程计恢复前保持停车。
4. **TF**：`map -> base_footprint` 必须由定位/建图链路提供，且 `frames.world`（默认 map）=
   costmap `global_frame`；真机启动顺序上先有 TF 再起本节点，否则会等到 TF 出现才激活 costmap。
5. **robot_profile**：`robot_model` 节点发布 `/robot_profile` 后，本节点会自动更新 costmap 足印与
   速度上限；确保它的足印与真实底盘一致，且 `inflation_radius >= 外接圆半径`。
6. **旧代码清理**：确认新链路稳定后再删 `planner/src/local_planner_node.cpp`、`planner/src/mppi.*`、
   `planner/include/planner/mppi.hpp` 及相关测试/参数。

## 真机需重新标定的参数

1. `mppi.ax_max/ay_max/az_max`：用底盘实际加速度留裕量（当前 0.8/0.8/2.0 是旧 planner 的限值）。
2. `mppi.vx_max/vy_max/wz_max`、`vx_std/vy_std/wz_std`、`temperature`：按 `RobotProfile` 与实车手感。
3. critic 权重（尤其 `PathFollowCritic` 决定巡航速度、`PathAlignCritic/PathAngleCritic` 决定贴线
   与航向、`ObstaclesCritic.critical_weight/repulsion_weight` 决定绕障距离）。
4. `esdf_layer.lethal_distance`、`inflation_layer.inflation_radius/cost_scaling_factor`：用实车
   足印 + 门洞/窄道场景标定（`lethal_distance` 过大会把 0.9 m 门洞堵死）。
5. `runtime.obstacle_timeout` 与 `topics.odom`：按障碍输入和里程计的实际频率与延迟。
6. `goal_checker.yaw_goal_tolerance` 默认 0.30 rad，可按航点任务的朝向精度要求调整。

## 已知限制 / 风险

- **贴图延迟**：costmap 的 ESDF 层在 costmap 更新线程里写入，控制周期读到的障碍最多滞后一个
  `1/update_frequency`（50 ms）；ESDF 自身时延另计。
- **窗口外策略默认 `free`**：与旧实现一致（ESDF 裁剪窗外视为自由），代价是局部窗口外盲区。若
  要求保守安全，可改 `outside_window_policy: lethal`，但需要 ESDF 覆盖 ≥ 滚动窗口，否则机器人会被
  自己“围住”。
- **`vx_min=0`**：不倒车；需要倒车脱困时把 `mppi.vx_min` 设为负值，并把顶层 `vx_min` 同步改负，
  同时确认 `PathAngleCritic` 的 forward-preference 模式仍符合预期。
- **未做 `evalControl` 实时性隔离**：MPPI 在本节点单线程 executor 里跑（400×40，实测毫秒级），
  costmap 有独立线程；若上更重的 batch/iterations，建议改多线程 executor 并显式加锁。
- **导航模式/急停**：旧链路里 `robot_control` 订阅 `/nav_web/navigation_enabled`、`/estop` 做联锁；
  新节点目前不消费这些话题。若由新节点直接驱动底盘，需要把这些联锁加到下游或后续版本。
- **多节点生命周期**：本节点是 `LifecycleNode` 但自行完成初始化（不依赖 lifecycle manager）；
  外部 lifecycle manager 若来管它，只会触发默认空回调，不影响运行，但不要依赖其状态。
