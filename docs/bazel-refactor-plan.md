# ORION 重构方案

> 一个核心 workspace，一套部署；客户端在外围，可替换。
> 实施状态：M0 扁平化已落地（`23db2df`）；M5 的 remote 脚本已落地并本地验证；M6 待切换默认入口。详见 `bazel-refactor-progress.md`。
> 结构 = cyan 的平铺核心 + `clients/`。

## 1. 目标结构

```text
ORION/
├── MODULE.bazel
├── .bazelrc / .bazelversion
├── bazel/              # 规则、平台、工具链
├── third_party/        # 外部依赖桥（ROS Jazzy、PCL/OpenCV/GTSAM…）
├── modules/            # 纯算法（无 ROS）+ ros2_launcher
├── ros/src/            # ROS 适配（节点、接口、插件、API 后端）
├── platform/           # 板级适配（astrall、m20）
├── remote/             # 构建、打包、部署、OTA、autostart
├── clients/            # 上位机（非 Bazel，可替换）
│   ├── web/            # 当前 demo（Nuxt）
│   ├── android/        # 预留
│   └── README.md       # 客户端契约
├── tools/              # bazel shim、离线脚本
├── config/             # 运行配置、可视化布局
├── docker/             # 开发/CI/sysroot 镜像
├── docs/
└── justfile
```

依赖只允许单向：

```text
third_party ──► modules ──► ros/src ◄── platform
                              │
                              │ nav_web: REST / WebSocket
                              ▼
                        clients/*（HTTP/WS，独立构建）

ros/src ──► remote ◄┄ clients/*（可选打包，默认不参与）
```

规则：

1. `modules/` 不出现 `rclcpp`、消息头、ROS 日志。
2. `ros/src/` 只做适配，不写算法。
3. `platform/` 只被 `modules/`、`ros/src/` 依赖。
4. `remote/` 不编译，只组合 Bazel 产物。
5. `clients/` 不含 BUILD 文件，不属于 Bazel 图；各客户端自己构建。
6. **删除 `clients/` 后，核心仍能构建、测试、部署。**
7. 客户端只依赖 `nav_web` 的 REST/WS 契约，不依赖任何 C++/ROS 符号。

与 cyan 对应：

| cyan | ORION |
| --- | --- |
| `bazel/` | `bazel/` |
| `third_party/` | `third_party/` |
| `modules/` | `modules/` |
| `ros/src/` | `ros/src/` |
| `platform/` | `platform/` |
| `remote/` | `remote/` |
| `config/`、`docker/` | `config/`、`docker/` |
| `web`（无） | `clients/web`（demo，非核心） |

M0 把 `nav-ws` 收敛进主仓：`src/` → `ros/src/`，算法 → `modules/`，板级 → `platform/`，部署 → `remote/`；`web/` → `clients/web/`。之后不再有 `nav-ws/`、`web/` 顶层目录。

## 2. 核心与客户端

`nav_web` 是核心内的 API 后端：

- 位置：`ros/src/nav_web`，作为 ROS 节点运行。
- 对外：REST + WebSocket，绑定 `127.0.0.1:18091`，由客户端或反向代理接入。
- 版本：`GET /api/version`、`GET /api/health`；变更需契约测试。
- 契约文档：`clients/README.md`。

`clients/` 是消费者：

| 目录 | 构建 | 状态 |
| --- | --- | --- |
| `clients/web` | npm / Nuxt | 当前 demo |
| `clients/android` | Gradle | 预留 |
| `clients/ios` | Xcode | 预留 |

约束：

- 客户端不读 ROS 源码、不链接 C++、不复制核心算法。
- 客户端构建失败不阻塞核心 CI。
- 机器人发布包默认不含客户端；需要演示时显式 `--client web`。
- Web 的 Node 运行时、`.output`、`healthz` 只在 demo 打包时出现。

## 3. 核心构建

```text
bazel/platforms        linux_x86_64 / linux_arm64
bazel/toolchains       clang cross + native（sysroot）
bazel/macros           cc / ros2 / rosidl / wrapper
third_party/ros        system Jazzy 桥
third_party/native     PCL / OpenCV / GTSAM / Ceres / octomap / ...
```

- x86：宿主 GCC 13 + `/opt/ros/jazzy`。
- arm64：一份 Ubuntu 24.04 sysroot（`docker/sysroot/arm64.Dockerfile`），x86 交叉，板端原生兜底。
- `-march=armv8.2-a`；`mid360_driver` 单独 `gnu++20`。
- 消息：`ros/src/<pkg>:<pkg>_cc`，`rosidl` 生成。
- 节点：`ros/src/<pkg>:<pkg>_node`，`ros2_cc_binary`。
- 插件：`cc_shared_library` + `plugins.xml`。
- 启动：`modules/ros2_launcher`，`build_profile.yaml` + `node_registry.yaml` + `launch/param`。

## 4. 部署

照 cyan 的 `remote/`：

```text
remote/
├── build_targets.yaml
├── deploy_targets.yaml
├── cross/build_cross.sh
├── build_remote.sh
├── package_orion.sh
├── collect_orion_libs.sh
├── deploy_to_boards.sh
├── package_ota.sh
├── ota_install.sh
├── launch_autostart.sh
├── disable_autostart.sh
├── setup_board_first_boot.sh
└── orion/{run.sh.template,exe.list,env.sh.template}
```

构建机产物：

```text
deploy/<artifact>/
├── DEPLOY_VERSION
└── orion/
    ├── bin/            # 节点、nav_web
    ├── lib64/          # typesupport、插件、第三方 .so
    ├── config/
    ├── env.sh
    ├── run.sh
    └── exe.list
```

板端：

```text
/opt/orion/
├── release/<tag>/orion/...   不可变
└── current -> release/<tag>

~/orion_deploy/orion/...      dev deploy
```

- `DEPLOY_VERSION` 留在构建机；板端最后写 `DEPLOY_MANIFEST.toml`。
- 无 manifest 不启动；release 要求 `current` 与 manifest 的 tag/commit 一致。
- 激活：`deploy_to_boards.sh --release TAG --activate` 或 `orion-env switch TAG`。
- 回滚：重新部署旧 tag 并激活，release 不重编。
- 开机启动：`launch_autostart.sh` 注册 `orion_autostart_<dir>.service`。
- OTA：`package_ota.sh` / `ota_install.sh`。

Demo 客户端默认不打包。需要时：

```bash
./remote/package_orion.sh --artifact rk3588 --client web
```

产物追加：

```text
orion/clients/web/
├── node/bin/node
└── console/.output/
```

`env.sh` 注入 `HOST/PORT/NAV_BACKEND/CAMERA_*/LICHTBLICK_*`；`run.sh` 仅在 `--client web` 打包且配置启用时启动它。Android 等后续客户端不进入发布包，各自分发。

## 5. 迁移

| 阶段 | 内容 |
| --- | --- |
| M0 | `nav-ws` 收敛进主仓；`src` → `ros/src`；建 `modules/platform/remote/bazel/third_party`；`web/` → `clients/web/`；根 workspace 冒烟 |
| M1 | `rosidl` 宏 + `drdds`/`robot_control`/`robot_model` |
| M2 | `modules/` 抽取 + gtest |
| M3 | 逐包 BUILD + `ros2_launcher` 接入；`nav_web` API 契约测试 |
| M5 | `remote/` 构建、打包、部署、release/activate、OTA、autostart |
| M6 | 默认走 Bazel；删旧 `deploy/`、旧脚本、colcon 入口 |
| M4（可选） | demo 客户端打包 `--client web`；不阻塞核心 |

节点顺序：

```text
costmap_2d → occupancy_map_2d → esdf → filter → ground_segmentation
→ planner → nav2_mppi_planner → robot_control → robot_model
→ relocalization → point_lio_backend → nav_web
→ astrall_hardware / m20_hardware / mid360_driver → bringup → sim
```

迁移期 overlay：

```bash
source /opt/ros/jazzy/setup.bash
source ros/install/setup.bash
source bazel-bin/ros/prefix/setup.bash
```

## 6. 验收

```bash
bazel test --config=unit //modules/... //ros/...
bazel build --config=arm64 --config=board_opt //...
./remote/cross/build_cross.sh --board rk3588
./remote/package_orion.sh --artifact rk3588
./remote/deploy_to_boards.sh --board rk3588 --autostart enable
```

标准：

- `rm -rf clients/` 后，上述命令仍全部通过。
- 干净板子：`setup_board_first_boot.sh` + release 即可部署、启停、回滚。
- 无 manifest 拒绝启动；release 未激活不进入生产。
- `bench-sim`/`bench-bag` 差异 ≤ 5%。
- 模块单测 < 2 分钟；纯算法增量重建 < 10 秒。

## 7. 风险

| 风险 | 对策 |
| --- | --- |
| 交叉工具链与板端系统库不一致 | 统一 24.04 sysroot；release 前 `check_sysroot` |
| `-march=native`、C++20、OpenMP 差异 | 每 PR 过 arm64 编译门禁 |
| pluginlib 加载失败 | M3 首周用 mppi 插件实测 |
| 升级失败 | manifest 最后写；`.prev` 保留；未激活不生效 |
| 客户端侵入核心 | 核心 CI 不依赖 `clients/`；API 契约测试 |
| 双构建维护 | 过渡期限定两个 release；M6 删旧路径 |

## 8. 首批 PR

1. M0 结构收敛 + 根 workspace 冒烟；`clients/` 边界落地。
2. `rosidl` 宏 + 三个消息包 + arm64 门禁。
3. `modules/geometry` + `costmap_core` + 双架构单测。
4. `ros2_launcher` + `build_profile.yaml`。
5. `nav_web` API 契约测试（`/api/health`、`/api/version`、WS）。
6. `remote/` 构建/打包/部署脚本 + 首次 release。
7. 其余节点迁移 + OTA + 默认切 Bazel。
8. （可选）demo 客户端打包 `--client web`。
