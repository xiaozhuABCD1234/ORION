# 哨兵导航 · Lichtblick

机载电脑运行 ROS 2 Jazzy 和哨兵分支构建的 Lichtblick 容器（运行时仍基于官方镜像），局域网浏览器访问 8080，直接连接同一主机的 8765。
**仅在可信的调试网络启用。两个端口都没有身份认证，能访问 8765 的客户端可以下发导航目标。**

## 启动

在已安装 Docker Compose 的机载电脑上，从 ORION 根目录执行。已有完整工作区时可以只重建 `bringup` 包。

```bash
just --justfile deploy/justfile deps
just --justfile deploy/justfile build
just --justfile deploy/justfile check
deploy/lichtblick/build.sh
docker compose -f deploy/lichtblick/docker-compose.yml up -d --force-recreate
cd nav-ws
just sim web:=true
```

构建脚本会在临时目录中克隆固定版本并应用补丁，退出时清理本次构建目录。
可设置 `LICHTBLICK_SOURCE` 指向已检出该版本的本地 Git 仓库。脚本只读取其 HEAD 提交，
保留原工作区的修改和未跟踪文件。

仿真沿用原有 RViz 默认值。只看浏览器时运行 `just sim web:=true rviz:=false sim_headless:=true`。
要观察动态障碍预测，再加 `local_controller:=mppi sim_crossing:=true`。真机与仿真请分开运行，二者共用 8765。
真机使用已标定的 [profile](../../nav-ws/robots/README.md)，在 `nav-ws` 中执行以下命令。

```bash
just run profile=/absolute/path/sentry.yaml web=true
```

也支持 `profile:=/absolute/path/sentry.yaml web:=true`。systemd 部署时在
`/etc/orion/nav-stack.env` 设置 `NAV_STACK_WEB=true`，按[真机部署说明](../README.md)重启导航。
Web 默认关闭。该开关只启动 Bridge 和目标转换节点，网页容器单独启停。

## 浏览器

在 Chrome 或 Chromium 打开 `http://哨兵IP:8080/`。本机可以直接打开
[哨兵导航](http://127.0.0.1:8080/)。首页只指定 WebSocket 数据源，首次使用由镜像内置的哨兵布局加载。
复访时 Lichtblick 会恢复本地布局和视角。若出现空相机面板、旧模型或 `/move_base_simple/goal`，
可用下方完整地址导入布局一次，再从首页连接。导入同名布局前请另存需要保留的自定义配置。

```text
http://哨兵IP:8080/?ds=foxglove-websocket&ds.url=ws://哨兵IP:8765/&layoutUrl=http://哨兵IP:8080/orion-sentry.layout.json
```

- 3D 面板以 TF 根 `map` 为固定参考，跟随 `base_footprint` 的位置，视角不随底盘转向。跟车时机器人始终在画面中央，行驶时地图会移动。要像固定视角的 RViz 那样观察车体移动，可在 **Settings → Frame → Display frame** 选择 `map`。打开左侧面板可切换图层，右边保留原生视角和测距工具。
- 等地图、代价图和模型出现，选择右侧最下方的 **Publish pose**。单击可通行位置会立即发送位置目标。要同时指定方向，请从目标位置拖出紫色箭头，松开时发送。拖动不足 4 像素按单击处理。黄色为全局路径，局部轨迹和动态障碍由当前规划器发布。
- 更换镜像后刷新页面。仿真可按箭头对齐。当前实车的雷达与 IMU 一起随云台旋转，无法确认底盘朝向。拖箭头时实车仅执行位置段，到位后在 `/planner/global_status` 报告 `chassis_heading_unavailable`，不会继续转动或报告朝向已达标。
- 若车轮与底盘分离，将 **Scene → Mesh up axis** 设为 **Z-up**。布局已开启 **Transforms → Settings → Enable preloading**。
- 修改部署配置后用 `docker compose -f deploy/lichtblick/docker-compose.yml up -d --force-recreate` 重新注入默认布局。网页直接使用镜像的原生入口，不注入脚本或修改浏览器的布局存储。

### 选点后未出现路径

在与导航进程相同的 ROS 域观察两处消息，分别运行 `ros2 topic echo /_sentry_web/goal_point --once` 和
`ros2 topic echo /goal_point --once`，再从网页单击。拖箭头时把这两个话题末尾的 `goal_point` 换成 `goal_pose`。前者是浏览器输入，后者是规划器收到的地图坐标。
若只有输入，查看 `sentry_web_goal` 的 TF 或姿态拒绝日志。若两处都有消息，查看 `/planner/global_status` 和
`/planner/local_plan_status`。

若连输入都没有，核对 **Publish → Type** 为 **Pose**，话题为 `/goal_pose`。
浏览器重新连接或切换面板时，Bridge 会记录发布通道注销和重新登记。判断目标是否真正发出，应以两个 ROS 话题是否收到消息为准。

## 数据和权限

[Bridge 配置](../../nav-ws/robots/sentry/web.yaml) 限制可读话题和模型资源。只接受 `/goal_point` 和 `/goal_pose` 两种导航目标，规划状态只读。通用的 `/clicked_point` 和 `/initialpose` 工具没有发布权限。参数、服务、速度和急停指令也不开放。
当前构建修复了原生 3D 面板的发布生命周期和目标拖拽。Jazzy 的 `visualization_msgs/Marker` 与镜像内置定义仍可能存在常量差异告警，该告警不影响消息字段解析和局部轨迹显示。

Lichtblick 使用显示坐标系和浏览器时间。Bridge 将两种输入重映射到 `/_sentry_web/` 下的同名话题，白名单按重映射后的 ROS 名称匹配。
`web_goal.py` 仅接收 `map` 或 `base_footprint` 的有效 PointStamped 或 PoseStamped，按 ROS 时钟盖章，向对应目标话题发布地图坐标。
跟车时若 TF 缺失或与当前 ROS 时间相差超过 0.5 秒，会丢弃该目标。RViz 发布路径保持原样。

Bridge 至少需要 3.7.0 才能执行客户端发布白名单。若系统 Jazzy 包过旧，`deps` 在 amd64 或 arm64 上校验并解包官方 3.7.1 到
`nav-ws/.deps`，构建时随 `bringup` 安装。只有本次启动的 Bridge 使用这份库。找不到可用版本时 Web 启动会报错。
若固定版本已从 ROS 测试仓库移除，请更新系统的 `ros-jazzy-foxglove-bridge` 到符合要求的版本，再执行依赖检查和构建。

## 关闭

停止仿真或以 `web:=false` 重启导航。systemd 对应 `NAV_STACK_WEB=false`。
可用 `ss -ltn 'sport = :8765'` 确认端口已关闭。仅停止网页容器仍会保留正在运行的 Bridge。
在 ORION 根目录执行 `docker compose -f deploy/lichtblick/docker-compose.yml down` 停止网页。
