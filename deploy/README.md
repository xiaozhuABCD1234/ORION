# ORION 部署层（deploy/）

nav-ws 只保留 ROS 2 导航内核（源码、launch、测试）与 C++（rclcpp）后端。依赖安装、构建入口、
开机自启、运行包装脚本与机器相关路径归本目录管理，部署改动不再需要改 `nav-ws/`。
浏览器前端（导航页面、相机/云台控制台）在独立仓库 `web/`，与本目录共同完成构建。

## 快速开始

所有任务通过 deploy 自己的 justfile 调用（可在仓库根目录执行，不依赖当前目录）：

```bash
alias djust='just --justfile deploy/justfile'

djust deps --check     # 只检查系统依赖
djust deps             # 安装缺失依赖（内部 sudo；D435i 加 --with-udev）
djust build           # 构建 nav-ws（参数透传，如 djust build --packages-select bringup）
djust web-build       # 构建导航页面与相机控制台前端（Node ≥ 20.19）
djust check           # 部署自检：不写系统、不启动服务
```

`djust deps` 会调用 `sudo apt-get`；systemd 安装与启停见下文。

## 目录

| 路径 | 说明 |
| --- | --- |
| `deploy/justfile` | 部署任务入口（依赖、构建、自检、服务控制）；`check` 配方做文件/语法/单元/依赖自检 |
| `deploy/install-deps.sh` | 依赖检查/安装，支持 `--check`、`--dry-run`、`--with-udev` |
| `deploy/install-systemd.sh` | 渲染单元中的路径并安装；`--dry-run` 只校验不落盘 |
| `deploy/systemd/nav-web@.service` | nav_web 上位机（按用户实例化） |
| `deploy/systemd/nav-prior-map@.service` | 先验地图定位，依赖同名用户的 `nav-web@` |
| `deploy/scripts/run_nav_web.sh` | 上位机启动包装：加载 ROS、定位后端可执行文件、转交参数（相机控制台由 nav_web 自己拉起） |
| `deploy/scripts/run_prior_map.sh` | 先验图定位启动包装 |

前端源码不在本仓库、也不在 `nav-ws/`：

| 路径 | 说明 |
| --- | --- |
| `web/nav-console/` | 导航上位机页面（Nuxt 4 SPA），产物 `.output/public/` 由 nav_web 直接读取 |
| `web/web-console-demo/` | 相机/云台控制台（Nuxt），产物 `.output/` 由 nav_web 拉起，端口 18091 |

单元里的 `@ORION_ROOT@`、`@NAV_WS_DIR@` 在安装时替换为当前仓库实际路径，
因此仓库不必固定在 `~/Projects/nav-ws`。

## 依赖

`djust deps` 安装的 apt 包：

- ROS 2 Jazzy：`pcl-ros`、`pcl-conversions`、`octomap-server`、
  `octomap-rviz-plugins`、`realsense2-camera`、`nav2-map-server`、
  `nav2-lifecycle-manager`
- `libgtsam-dev`（Ubuntu 24.04 仓库即 4.2；若发行版没有该包，按 GTSAM 官方文档
  源码安装 4.2 到 `/usr/local`）
- C++ 后端编译依赖：`nlohmann-json3-dev`、`libpng-dev`、`zlib1g-dev`、`libssl-dev`、
  `libboost-system-dev`、`libgtest-dev`
- `git-lfs`、`just`

其他要求：

- **Node ≥ 20.19**（Nuxt 4 / Vite）：apt 的 `nodejs` 通常是 18，建议用 nvm/NodeSource；
  只跑 ROS 端、不构建前端时可忽略，相机控制台会自动跳过。
- **realsense udev 规则**：接 D435i 时用 `djust deps --with-udev` 下载安装；
  离线环境按脚本失败提示手动放置 `99-realsense-libusb.rules`。

## 无目标机时的验证

没有机器人或目标机时，用以下方式验证部署链路，全部不联网、不写系统：

```bash
djust deps --check            # 依赖是否齐全（缺失返回非 0）
djust install-systemd-check   # 渲染单元 + systemd-analyze verify
djust check                   # 上述 + 脚本语法、文件完整性、后端/前端产物前置条件
./deploy/install-deps.sh --dry-run --with-udev   # 只看将执行的命令
```

`djust build` 仍可在开发机执行，验证 colcon 构建；真正开机自启、端口占用、
设备权限只能在目标机上确认。

## systemd 安装与启用

前置条件：`djust build` 与 `djust web-build` 已执行（C++ 后端随 colcon 构建安装，
不再需要 Python 虚拟环境）。

```bash
sudo ./deploy/install-systemd.sh "$USER"   # 或 djust install-systemd "$USER"

sudo systemctl start  nav-web@$USER
sudo systemctl status nav-web@$USER
journalctl -u nav-web@$USER -f
sudo systemctl start  nav-prior-map@$USER   # 需要先验地图时手动启动
```

`nav-web@` 已 `enable`，随开机启动；`nav-prior-map@` 按需手动启动。

## 环境变量

脚本从自身位置推导 `ORION` 根目录与 `nav-ws`，以下变量可覆盖默认值。systemd
通过 `EnvironmentFile=-/etc/orion/nav-ws.env` 读取，文件按 `KEY=VALUE` 每行一项，
只写需要覆盖的变量。

| 变量 | 默认 | 说明 |
| --- | --- | --- |
| `NAV_WS_DIR` | `$ORION_ROOT/nav-ws` | nav-ws 工作区 |
| `ROS_DISTRO` | `jazzy` | 决定 `/opt/ros/<distro>/setup.bash` |
| `NAV_WEB_PORT` | `18090` | 上位机端口 |
| `NAV_WEB_MAP_FRAME` / `NAV_WEB_BASE_FRAME` | `map` / `base_footprint` | 坐标帧 |
| `NAV_WEB_BAGS` / `NAV_WEB_MAPS` | `bags` / `PCD/web` | 录包与存图目录（相对 nav-ws） |
| `ORION_WEB_DIR` | `$ORION_ROOT/web` | 前端仓库根目录 |
| `NAV_WEB_STATIC_DIR` | `$ORION_WEB_DIR/nav-console/.output/public` | 导航页面构建目录 |
| `NAV_WEB_CAMERA_CONSOLE_DIR` | `$ORION_WEB_DIR/web-console-demo` | 相机控制台目录 |
| `NAV_WEB_CAMERA_PORT` / `NAV_WEB_CAMERA_DATA` | `18091` / `~/.ros/nav_web/camera-console` | 相机控制台端口与数据目录 |
| `NAV_PRIOR_MAP_DIR` | `$NAV_WS_DIR/PCD` | 先验地图目录 |
| `NAV_PRIOR_MAP_YAML` | `map_loops_cropped_1.yaml` | 先验 2D 地图 |

非 systemd 场景可直接：

```bash
export NAV_WEB_PORT=18090
./deploy/scripts/run_nav_web.sh
```

## 迁移说明

原 `nav-ws/scripts/systemd/`、`nav-ws/scripts/run_nav_web.sh`、
`nav-ws/scripts/run_prior_map.sh`，以及 nav-ws README 中的依赖安装步骤，已迁入
本目录：

- 单元文件名由 `nav-web.service` 改为模板 `nav-web@.service`，原单元里
  `User=%i` 在非模板单元下取不到值，且 `nav-prior-map@` 依赖的
  `nav-web@%i.service` 此前并不存在，本次一并修正；
- 路径不再写死 `/home/<user>/Projects/nav-ws`，改由安装脚本渲染；
- `just realsense-setup` 是从未实现的配方，改由 `djust deps --with-udev` 承担；
- 相机控制台启动逻辑收拢到 nav_web 后端，`nav_web.launch.py` 与部署包装不再各自复制；
- 导航页面（原 `nav-ws/src/nav_web/frontend`）与相机控制台源码（原
  `nav-ws/src/nav_web/camera_console`）迁到 `web/nav-console`、`web/web-console-demo`，
  `nav-ws` 只保留后端；前端产物不再打进 `share/nav_web`；
- 后端由 Python（FastAPI + rclpy）重构为 C++（rclcpp + Boost.Beast + libpng），
  REST/WebSocket 契约不变；`.venv-nav-web` 与 `requirements.txt` 不再需要；
- `fuse_maps.py` 属离线地图工具，仍留在 `nav-ws/scripts/`。

旧的 systemd 单元若已安装，请先 `sudo systemctl disable --now nav-web`（如启用过）
并删除 `/etc/systemd/system/nav-web.service`，再执行上面的安装步骤。
