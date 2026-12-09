# ORION 部署层（deploy/）

nav-ws 同时保留 ROS 2 导航内核（源码、launch、测试）与原生零 ROS 管线
（`build-native/orion_nav`）。`nav_web` 已是纯 C++（零 rclcpp / 零 ros2 bag）后端，
通过 Unix socket IPC（默认 `/tmp/orion_nav/nav.sock`）连接 `orion_nav`。
依赖安装、构建入口、开机自启、运行包装脚本与机器相关路径归本目录管理，部署改动不需要改
`nav-ws/` 或 `web/`。

> 去 ROS 化过渡期：`nav-web@` 仍可独立启动并服务 REST/WS，但必须有进程提供
> `orion_nav` IPC（`orion_nav --ipc ...`）；当前 `nav-stack@` 启动的是 ROS 导航栈，
> 尚未内置 IPC 桥，页面会显示“导航后端未连接”。原生栈上线时把 `nav-stack` 替换为
> `orion_nav --profile ... --ipc ...` 即可。

ORION 控制台是独立仓库 `web/console` 中的 Nuxt 应用，由 Nitro（Node）在 **18090** 对外服务，
并把 `/nav-api/**`、`/nav-ws/state` 反代到 `nav_web`；`nav_web` 只监听 **127.0.0.1:18091**。
Lichtblick 是独立于 ORION 导航菜单的网页应用，由同机 Docker 容器在 **18092** 自托管。
导航栈可另行启动只读 Foxglove WebSocket bridge（默认 **8765**）。浏览器直接访问
`http://<机器人主机>:18092/?ds=foxglove-websocket&ds.url=ws://<机器人主机>:8765/`，即可加载 ORION 默认布局并连接 ROS 数据。

## 快速开始

所有任务通过 deploy 自己的 justfile 调用（可在仓库根目录执行，不依赖当前目录）：

```bash
alias djust='just --justfile deploy/justfile'

djust deps --check     # 只检查系统依赖
djust deps             # 安装缺失依赖（内部 sudo；D435i 加 --with-udev）
djust build            # 构建 nav-ws：colcon 包 + 原生零 ROS 栈（参数透传，如 djust build --packages-select bringup）
djust web-build        # 构建 Web 控制台产物（Node ≥ 20.19）
djust check            # 部署自检：不写系统、不启动服务
djust install-systemd "$USER"   # 安装并启用 nav-web@ / orion-web@ / Lichtblick
djust start            # 启动 nav_web、Web 控制台和 Lichtblick
```

`djust deps` 会调用 `sudo apt-get`；systemd 安装与启停见下文。

## 目录

| 路径 | 说明 |
| --- | --- |
| `deploy/justfile` | 部署任务入口（依赖、构建、自检、服务控制）；`check` 配方做文件/语法/单元/依赖自检 |
| `deploy/install-deps.sh` | 依赖检查/安装，支持 `--check`、`--dry-run`、`--with-udev` |
| `deploy/install-systemd.sh` | 渲染单元中的路径并安装/启用；`--dry-run` 只渲染与校验，不落盘 |
| `deploy/systemd/nav-web@.service` | `nav_web` C++ 后端（按用户实例化，127.0.0.1:18091） |
| `deploy/systemd/orion-web@.service` | Web 控制台（Nitro，按用户实例化，18090），依赖同名用户的 `nav-web@` |
| `deploy/systemd/nav-prior-map@.service` | 先验地图定位，按需手动启动，依赖同名用户的 `nav-web@` |
| `deploy/systemd/nav-stack@.service` | 上位机「重启导航栈」使用的实时 SLAM 和导航服务，按需启动 |
| `deploy/systemd/orion-lichtblick.service` | Docker 自托管 Lichtblick 网页服务（18092） |
| `deploy/visualization/orion-3d-layout.json` | Lichtblick 默认 3D 布局 |
| `deploy/scripts/run_nav_web.sh` | 后端启动包装：优先使用 build-native 产物，检查可执行文件、转交 IPC/参数并只监听回环 |
| `deploy/scripts/run_web_console.sh` | Web 控制台启动包装：检查 Nitro 产物与 node，注入端口/反代/数据目录后 `exec node` |
| `deploy/scripts/run_prior_map.sh` | 先验图定位启动包装 |
| `deploy/scripts/run_nav_stack.sh` | 按底盘和雷达标定配置启动实时导航栈 |

Web 源码在独立仓库 `web/`，部署只消费其中的构建产物：

| 路径 | 说明 |
| --- | --- |
| `web/console/` | 单一 Nuxt 应用：导航上位机 + 相机/云台控制台；产物 `.output/server/index.mjs` 由 Nitro 运行 |
| `web/console/app/pages/` | 页面入口（导航、云台、设备、预置位、设置等） |
| `web/console/server/` | Nitro server 路由：`/nav-api/**`、`/nav-ws/state` 反代 nav_web，相机代理等 |

单元里的 `@ORION_ROOT@`、`@NAV_WS_DIR@` 在安装时替换为当前仓库实际路径，
因此仓库不必固定在 `~/Projects/ORION`。

## 端口与进程

| 端口 | 监听 | 进程 | 说明 |
| --- | --- | --- | --- |
| `18090` | `0.0.0.0`（`WEB_HOST` 可改） | `orion-web@<user>` → `node .output/server/index.mjs` | ORION 页面 + `/nav-api/**` + `/nav-ws/state` |
| `18091` | `127.0.0.1`（固定） | `nav-web@<user>` → `nav_web` | 仅本机 REST `/api/**` 与 WebSocket `/ws/state`，不直接对外 |
| `18092` | `0.0.0.0`（`LICHTBLICK_BIND` 可改） | `orion-lichtblick` → Docker | Lichtblick 自托管 Web UI；默认布局由容器挂载 |
| `8765` | `0.0.0.0` | `foxglove_bridge` | ROS 2 只读 WebSocket；由 nav-stack 或 prior-map launch 管理 |

`orion-web@` 通过 `Wants=`/`After=` 与 `nav-web@` 成对启动；Lichtblick 是独立服务，故障不影响
ORION 控制台。Lichtblick 与 bridge 默认供机器人内网访问且不提供登录；bridge 关闭 ROS 发布、服务调用和参数能力。

## 依赖

`djust deps` 安装的 apt 包：

- ROS 2 Jazzy：`pcl-ros`、`pcl-conversions`、`octomap-server`、`foxglove-bridge`、
  `octomap-rviz-plugins`、`realsense2-camera`、`nav2-map-server`、
  `nav2-lifecycle-manager`、`nav2-core`、`nav2-util`、`nav2-costmap-2d`、
  `nav2-mppi-controller`、`nav2-theta-star-planner`、`small-gicp-vendor`、`gz-sim-vendor`、
  `gz-plugin-vendor`、`gz-transport-vendor`、`gz-msgs-vendor`
- 璇玑 Astrall 底盘驱动（轮足四足机器狗，`astrall_hardware` 包）不需要额外 apt 包；
  真机要带厂商 SDK 压缩包构建：`colcon build --packages-select astrall_hardware
  --cmake-args -DASTRALL_SDK_ZIP=<ASTRALL_SDK_1.1.1.zip>`，无 SDK 时只构建速度仲裁节点
  与单元测试（`astrall_bridge` 不构建，bringup 会给出重建提示）
- `libgtsam-dev`（Ubuntu 24.04 仓库即 4.2；若发行版没有该包，按 GTSAM 官方文档
  源码安装 4.2 到 `/usr/local`）
- C++ 后端编译依赖：`nlohmann-json3-dev`、`libpng-dev`、`zlib1g-dev`、`libzip-dev`、
  `libssl-dev`、`libboost-system-dev`、`libboost-url-dev`、`libyaml-cpp-dev`、
  `libgtest-dev`、`pkg-config`（探测 libzip）
- `ffmpeg`：Web 控制台从海康或小云台读取 RTSP 画面时需要；`djust deps` 会一并安装。
- `docker.io`（Lichtblick 容器运行时）、`git-lfs`、`just`

其他要求：

- **Node ≥ 20.19**（Nuxt 4 / Nitro）：apt 的 `nodejs` 通常是 18，建议用 nvm/NodeSource。
  构建与运行 `orion-web` 都必须满足该版本；Lichtblick 本身由 Docker 镜像提供。
- **realsense udev 规则**：接 D435i 时用 `djust deps --with-udev` 下载安装；
  离线环境按脚本失败提示手动放置 `99-realsense-libusb.rules`。

## 构建 Web 控制台

```bash
djust web-build     # 等价于 cd web && npm ci && npm run build
```

产物为 `web/console/.output/server/index.mjs`，由 `run_web_console.sh` 用 node 启动；
没有该文件时 `orion-web@` 会立即报错退出，`djust check` 会给出 warn。

## 无目标机时的验证

没有机器人或目标机时，用以下方式验证部署链路，全部不联网、不写系统：

```bash
djust deps --check            # 依赖是否齐全（缺失返回非 0）
djust install-systemd-check   # 渲染部署单元 + systemd-analyze verify
djust check                   # 上述 + 脚本语法、文件完整性、后端/Web 产物前置条件
./deploy/install-deps.sh --dry-run --with-udev   # 只看将执行的命令
```

`djust build` 仍可在开发机执行，验证 colcon 构建；真正开机自启、端口占用、
设备权限只能在目标机上确认。

## systemd 安装与启用

前置条件：`djust build` 与 `djust web-build` 已执行。`djust build` 会先跑 colcon，
再跑 `just native-build` 产出 `nav-ws/build-native/`（`nav_web` 与 `orion_nav` 已退出
colcon 构建）；Web 控制台产物由 npm 构建。`djust deps` 会安装 Docker 与
Foxglove bridge。

```bash
sudo ./deploy/install-systemd.sh "$USER"   # 或 djust install-systemd "$USER"

sudo systemctl start  nav-web@$USER orion-web@$USER orion-lichtblick
sudo systemctl status nav-web@$USER orion-web@$USER orion-lichtblick
journalctl -u nav-web@$USER -u orion-web@$USER -u orion-lichtblick -f
sudo systemctl start  nav-prior-map@$USER   # 需要先验地图时手动启动
```

`nav-web@`、`orion-web@` 与 `orion-lichtblick` 已 `enable`，随开机启动；`nav-prior-map@` 按需手动启动。
第一次启动 Lichtblick 时 Docker 会从 GHCR 拉取 `ghcr.io/lichtblick-suite/lichtblick:latest`。
Lichtblick 网页入口为 `http://<机器人主机>:18092`；ROS 数据连接地址为
`ws://<机器人主机>:8765/`。两者可独立于 ORION 控制台启动和使用。

### 上位机重启导航栈

先在目标机的 `/etc/orion/nav-stack.env` 配好底盘和该机器的 MID-360 安装标定文件，例如：

```dotenv
NAV_STACK_CHASSIS=m20
NAV_STACK_PROFILE=/etc/orion/m20-calibration.yaml
```

`NAV_STACK_CHASSIS` 也可设为 `astrall`。M20 默认使用原生 `/NAV_CMD`，需要 SDK 后端时设置
`NAV_STACK_M20_BACKEND=sdk`。导航页的「重启导航栈」会停止当前导航和人工接管，再启动或重启同名用户的
`nav-stack@`，网页、Lichtblick 和 `nav_web` 保持运行；nav-stack 会自动启动只读 Foxglove bridge。
`install-systemd` 为网页运行用户安装该实例的重启权限。
服务日志可用 `journalctl -u nav-stack@$USER -f` 查看。

### 先验地图重定位

需要让导航栈以先验地图重定位模式启动时，在 `/etc/orion/nav-stack.env` 追加：

```dotenv
NAV_STACK_RELOCALIZATION=1
NAV_STACK_RELOCALIZATION_PARAMS=/home/kq/Projects/ORION/nav-ws/PCD/relocalization_indoor.yaml
NAV_STACK_REQUIRE_RELOCALIZATION=1
```

`NAV_STACK_RELOCALIZATION_PARAMS` 是重定位参数 yaml（内含 `map.path`，指向先验 PCD）；
`NAV_STACK_REQUIRE_RELOCALIZATION=1` 表示配准成功前不发布导航用的 `map` TF。改完后在导航页点
「重启导航栈」即以该模式启动。导航页的「重新定位」按钮调用 `/relocalization/trigger` 重新配准，
状态字段见 `GET /api/state` 的 `relocalization`。去掉这三行并重启即可退回在线建图模式。

## 环境变量

脚本从自身位置推导 ORION 根目录、`nav-ws` 与 `web`，以下变量可覆盖默认值。ROS、Web 与可视化服务分别
通过 `/etc/orion/nav-ws.env`、`/etc/orion/orion-web.env` 和 `/etc/orion/visualizer.env` 读取，文件按 `KEY=VALUE`
每行一项，只写需要覆盖的变量；`systemctl restart` 后生效。

| 变量 | 默认 | 所属单元 | 说明 |
| --- | --- | --- | --- |
| `NAV_WS_DIR` | `$ORION_ROOT/nav-ws` | `nav-web@` | nav-ws 工作区 |
| `ROS_DISTRO` | `jazzy` | `nav-web@` | 决定 `/opt/ros/<distro>/setup.bash` |
| `NAV_WEB_PORT` | `18091` | `nav-web@` | 后端监听端口（固定绑 `127.0.0.1`） |
| `NAV_WEB_MAP_FRAME` / `NAV_WEB_BASE_FRAME` | `map` / `base_footprint` | `nav-web@` | 坐标帧 |
| `NAV_WEB_CHASSIS_ENABLED_TOPIC` | `/astrall/enabled` | `nav-web@` | 底盘速度输出使能状态；M20 设置为 `/m20/enabled` |
| `NAV_WEB_CHASSIS_ENABLE_SERVICE` | `/astrall/enable` | `nav-web@` | 底盘速度输出使能服务；M20 设置为 `/m20/enable` |
| `NAV_WEB_BAGS` / `NAV_WEB_MAPS` | `bags` / `PCD/web` | `nav-web@` | 录包与存图目录（相对 nav-ws） |
| `ORION_WEB_DIR` | `$ORION_ROOT/web` | `orion-web@` | Web 仓库根目录 |
| `WEB_HOST` | `0.0.0.0` | `orion-web@` | Nitro 监听地址 |
| `WEB_PORT` | `18090` | `orion-web@` | Nitro 对外端口 |
| `NITRO_HOST` / `NITRO_PORT` | 同 `WEB_HOST` / `WEB_PORT` | `orion-web@` | Nitro 原生覆盖变量（一般不用） |
| `NAV_BACKEND` | `http://127.0.0.1:18091` | `orion-web@` | Nitro 反代的 nav_web 地址 |
| `ORION_WEB_DATA` | `$ORION_WEB_DIR/.data` | `orion-web@` | 云台配置等运行时数据目录（注入 `CAMERA_CONSOLE_DATA_DIR`） |
| `LICHTBLICK_IMAGE` | `ghcr.io/lichtblick-suite/lichtblick:latest` | `orion-lichtblick` | 自托管 Lichtblick 容器镜像 |
| `LICHTBLICK_BIND` / `LICHTBLICK_PORT` | `0.0.0.0` / `18092` | `orion-lichtblick` | Lichtblick 网页监听地址和主机端口 |
| `FOXGLOVE_PORT` | `8765` | `nav-stack@`、`nav-prior-map@` | Foxglove bridge 端口 |
| `NAV_PRIOR_MAP_DIR` | `$NAV_WS_DIR/PCD` | `nav-prior-map@` | 先验地图目录 |
| `NAV_PRIOR_MAP_YAML` | `map_loops_cropped_1.yaml` | `nav-prior-map@` | 先验 2D 地图 |

M20 部署时，在 `/etc/orion/nav-ws.env` 中设置以下两项；独立启动的 `nav-web@` 不会自动继承导航 launch 的 M20 参数：

```bash
NAV_WEB_CHASSIS_ENABLED_TOPIC=/m20/enabled
NAV_WEB_CHASSIS_ENABLE_SERVICE=/m20/enable
```

非 systemd 场景可直接：

```bash
export NAV_WEB_PORT=18091 WEB_PORT=18090 NAV_BACKEND=http://127.0.0.1:18091
./deploy/scripts/run_nav_web.sh &     # 或先启动 nav_web 服务
./deploy/scripts/run_web_console.sh
docker run -d --pull=missing --restart unless-stopped --name orion-lichtblick \
  --publish 0.0.0.0:18092:8080 \
  --volume "$PWD/deploy/visualization/orion-3d-layout.json:/lichtblick/default-layout.json" \
  ghcr.io/lichtblick-suite/lichtblick:latest
```

## 迁移说明

- 原 `nav-ws/scripts/systemd/`、`nav-ws/scripts/run_nav_web.sh`、
  `nav-ws/scripts/run_prior_map.sh`，以及 nav-ws README 中的依赖安装步骤，已迁入本目录；
  旧的 systemd 单元若已安装，请先 `sudo systemctl disable --now nav-web`（如启用过）
  并删除 `/etc/systemd/system/nav-web.service`，再执行安装步骤。
- 单元文件名由 `nav-web.service` 改为模板 `nav-web@.service`；路径不再写死
  `/home/<user>/Projects/nav-ws`，改由安装脚本渲染。
- 原先独立的两个前端（导航页面 `web/nav-console`、相机/云台控制台
  `web/web-console-demo`）**已合并为单一 Nuxt 应用 `web/console`**；原 `nav-console`
  与 `web-console-demo` 目录删除，`web/` 根只保留 workspaces 与 `console`、SDK。
- `nav_web` 不再托管前端静态文件、也不再拉起相机控制台：它只提供 REST `/api/**` 与
  WebSocket `/ws/state`，绑定 `127.0.0.1:18091`；对外页面与反代全部由 `orion-web@`
  （Nitro）承担。`--static-dir`、`--camera-console*` 等后端参数随之废弃。
- `NAV_WEB_STATIC_DIR`、`NAV_WEB_CAMERA_CONSOLE_DIR`、`NAV_WEB_CAMERA_PORT`、
  `NAV_WEB_CAMERA_DATA` 等前端相关环境变量已移除，改由 `ORION_WEB_DIR`、`WEB_HOST`、
  `WEB_PORT`、`NAV_BACKEND`、`ORION_WEB_DATA` 描述。
- `just realsense-setup` 是从未实现的配方，realsense udev 规则改由
  `djust deps --with-udev` 承担。
- 后端由 Python（FastAPI + rclpy）重构为 C++（rclcpp + Boost.Beast + libpng），
  REST/WebSocket 契约不变；`.venv-nav-web` 与 `requirements.txt` 不再需要。
- 与 nav_web 功能重叠的旧 `web_bridge` 已删除；网页侧统一走 nav_web 的 HTTP/WebSocket
  接口，`slam.launch.py` 的 `web:=` / `bags_dir:=` / `maps_dir:=` 参数一并移除。
- `fuse_maps.py` 属离线地图工具，仍留在 `nav-ws/scripts/`。
