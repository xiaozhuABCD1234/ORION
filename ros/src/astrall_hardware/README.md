# astrall_hardware

璇玑动力 **Astrall Hypertron 轮足四足机器狗**（四条腿、每条腿末端一个驱动轮）的底盘驱动包。

> 事实修正（2026-12-02）：Astrall 不是四轮全向底盘。厂商 SDK 1.1.1 只提供**机体系速度**
> `AstrallMove(vx, vy, vyaw)` 与步态状态机（DAMPING / FIXEDSTAND / MOVE(RL 步态) / 坦克模式 /
> 爬楼…），**没有轮关节/轮速闭环/轮式运动学接口**。因此本包不再使用
> `controller_manager` + `omni_wheel_drive_controller` + 4 轮 URDF 的"假四轮"模型
> （该实现已删除），改为"速度仲裁 + SDK 速度桥"。

## 链路

```text
local_planner_nav2 (/cmd_vel_nav, TwistStamped)      遥控 (/cmd_vel, Twist)
                    └──────────────┬──────────────────────────────┘
                                   ▼
                  astrall_cmd_vel_mux（导航/遥控/急停/导航使能 仲裁）
                                   ▼  /astrall/cmd_vel (Twist，机体系)
                         astrall_bridge（限幅/超时/心跳/使能/急停）
                                   ▼  SDK AstrallMove(vx, vy, vyaw)
                             轮足机器狗（步态由机身控制器负责）
```

- `local_planner_nav2`（`nav2_mppi_planner` 包）负责 MPPI 局部规划，输出 `TwistStamped`
  `/cmd_vel_nav` 与 `LocalTrajectory`（网页显示/降级链路）。
- `astrall_cmd_vel_mux` 做仲裁：急停 > 遥控（`/cmd_vel`，nav_web 在没有 `robot_control`
  节点时直发）> 导航（`/cmd_vel_nav`）；建图模式（`/nav_web/navigation_enabled=false`）下
  屏蔽导航速度。输出机体系 `Twist` 到 `/astrall/cmd_vel`（与旧 `astrall_bridge` 话题契约一致）。
- `astrall_bridge` 只做执行器职责：平移按模长限幅（斜向/横移不失真）、偏航限幅、指令超时
  归零、100 ms 心跳、SDK 使能/控制权/急停，失败自动关闭速度输出。

## 文件

| 路径 | 说明 |
| --- | --- |
| `include/astrall_hardware/cmd_vel_arbiter.hpp` | 仲裁纯逻辑（急停/遥控/导航 + 超时），gtest 覆盖 |
| `src/astrall_cmd_vel_mux.cpp` | 仲裁节点：`TwistStamped`/`Twist` 输入 → `Twist`/`TwistStamped` 输出 |
| `include/astrall_hardware/twist_limits.hpp` | 机体系速度限幅纯逻辑，gtest 覆盖 |
| `src/astrall_bridge.cpp` | 厂商 SDK 速度桥（仅带 `ASTRALL_SDK_ZIP` 构建） |
| `config/astrall_bridge.yaml` | 限幅/超时/心跳/话题参数 |
| `launch/astrall_control.launch.py` | 仲裁 + SDK 桥 |

## 构建

```bash
cd ORION
source /opt/ros/jazzy/setup.bash
# 无真机（只构建仲裁/测试）：
colcon build --packages-select astrall_hardware
# 真机（带厂商 SDK，构建 astrall_bridge）：
colcon build --packages-select astrall_hardware --cmake-args \
  -DASTRALL_SDK_ZIP="$HOME/下载/ASTRALL_SDK_1.1.1.zip"
```

`astrall_bridge` 缺失时 `astrall_control.launch.py` 会直接报错并给出重建命令，不会静默少起节点。

## 运行

```bash
# 底盘驱动（仲裁 + SDK 桥）；bringup 真机默认会 include 这个文件
ros2 launch astrall_hardware astrall_control.launch.py

# 仅桥接调试（不起仲裁，直接给 /astrall/cmd_vel 发 Twist）
ros2 launch astrall_hardware astrall_control.launch.py start_mux:=false
```

### 使能（沿用旧契约）

启动时只与底盘建立 SDK 连接，不会自动动起来。先用**原厂遥控器让机器狗进入行走模式**
（三档开关拨到 3），再拨回 1 释放控制权，然后：

```bash
ros2 service call /astrall/enable std_srvs/srv/SetBool "{data: true}"
ros2 topic echo /astrall/enabled        # 10 Hz 输出使能状态
```

- 设为 false：关闭输出、发零速、交还遥控器控制权；返回消息会说明交还是否得到确认。
- 失去控制权、退出行走模式或 SDK 调用失败会自动关闭输出，需重新手动使能。
- `/estop=true`：立即发零速并锁定（`/astrall/enabled=false`、`/astrall/estop_active=true`），
  解除后需重新使能才恢复输出。

### 速度限制

`/astrall/cmd_vel` 平移速度模长上限为 1.0 m/s（SW01 全地形模式上限）、偏航上限为 1.0 rad/s
（SDK 移动接口参数范围），
见 `config/astrall_bridge.yaml`。心跳周期 100 ms，速度刷新周期 20 ms，输入超过
`limits.command_timeout`（默认 0.25 s）没有更新时发零速。

### 联网（厂商手册）

机身地址 `10.18.10.100`，板卡地址 `10.18.10.200` ~ `10.18.10.209` 选未占用地址；
板卡 UDP 3600/3601 需可用。MID-360 走独立 Livox 驱动与网络配置。

## 与导航栈的关系

- 真机默认链路（`bringup/astrall_navigation.launch.py`）：
  `planner → nav2_mppi_planner (/cmd_vel_nav) → astrall_cmd_vel_mux → astrall_bridge → SDK`。
- 仿真链路（`just sim`）仍用 `robot_control/control_node` 跟踪 `LocalTrajectory` 并输出 `/cmd_vel`
  给 Gazebo，与本包无关。
- MPPI 用 `Omni` 模型（`vx/vy/wz`）。SDK 允许三轴速度，但**横移/原地侧移是否实际可执行取决于
  机器狗步态模式**，需真机确认；若不支持，把 `nav2_mppi_planner/config/local_planner.yaml` 的
  `mppi.motion_model` 改为 `DiffDrive`（或 `vy_max: 0`）。
