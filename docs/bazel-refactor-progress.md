# ORION Bazel 重构进度（M0 / M1 / M2 / M3）

> 对应方案：`docs/bazel-refactor-plan.md`
> 更新时间：2026-12-07
> 状态：M0 扁平化完成；M1、M2、M3 完成；M5 脚本已落并本地验证；M6 待切换默认入口

## 1. 已完成

### M0 扁平化（本轮）

`nav-ws` 子模块已收敛进主仓，`web` 子模块移到 `clients/web`，目录与 cyan 同构：

```text
bazel/  third_party/  modules/  ros/src/  platform/
remote/  clients/  config/  docker/  docs/  justfile
```

- `ros/src/`：原 `nav-ws/src/`
- `modules/`：原 `nav-ws/modules/`
- `remote/`：原 `deploy/`
- `clients/web/`：原 `web/`（submodule，路径已更新）
- `tools/scripts/`：原 `nav-ws/scripts/`
- colcon 在仓库根运行，`--base-paths ros/src`
- 所有 Bazel label：`//modules/...`、`//ros/src/...`；CI 全量 `//...`
- `tools/bazel`：优先 bazelisk，其次本机 `bazel-8.4.1`；`just build-bazel` 可直接用
- 提交：`23db2df refactor(workspace): 扁平化为 cyan 同构核心仓`
- `.bazelignore`、`.gitignore`、`justfile`、systemd 与启动脚本路径同步更新

验证：

```bash
bazel build --config=x86 //...        # 161 targets
bazel test  --config=x86 --config=unit //...  # 45/45
```

### M0 基建

| 项 | 文件 | 状态 |
| --- | --- | --- |
| Bazel workspace | `MODULE.bazel`、`.bazelversion`、`MODULE.bazel.lock` | ✅ 8.4.1 固定 |
| 平台 | `bazel/platforms/BUILD.bazel` | ✅ x86_64 / arm64 |
| 编译配置 | `.bazelrc` | ✅ x86 / arm64 / arm64_native / board_opt / board profile / unit / extended |
| Bazel 忽略 | `.bazelignore` | ✅ colcon、node_modules、web 产物 |
| C++ 宏 | `bazel/macros/cc.bzl` | ✅ `orion_cc_library`、`orion_cc_test`、`orion_extended_test` |
| ROS C++ 宏 | `bazel/macros/ros2.bzl` | ✅ 节点、插件 `.so`、测试、Python 节点 |
| runfiles 启动器 | `bazel/macros/ros2_wrapper.bzl`、`bazel/tools/ros2_node_wrapper.sh.tpl` | ✅ Jazzy 环境、typesupport 路径 |
| ROS 桥 | `third_party/ros/jazzy_repo.bzl`、`ros_cc.BUILD`、`ros_py.BUILD` | ✅ 系统 `/opt/ros/jazzy`，按包拆 target |
| 交叉工具链 | `bazel/toolchains/orion_clang_*` | ✅ clang + sysroot + aarch64 binutils/lld（可选） |
| sysroot 镜像 | `docker/sysroot/arm64.Dockerfile`、`export.sh` | ✅ 可构建/导出，CI 已接入 |
| CI | `.github/workflows/bazel.yml` | ✅ x86 测试、arm64 交叉、arm64 原生（需 runner） |
| 冒烟 target | `bazel/smoke/` | ✅ x86 构建/运行/测试通过 |

> Bazel 的 `bazel-bin` / `bazel-out` / `bazel-<workspace>` convenience symlink
> 已通过 `common --experimental_convenience_symlinks=ignore` 关闭，仓库根目录
> 不再生成 `bazel-*`。需要产物路径时用 `bazel info bazel-bin`。

### M1 接口

| 项 | 文件 | 状态 |
| --- | --- | --- |
| rosidl 生成器（Jazzy 适配） | `bazel/tools/generate_rosidl.py` | ✅ |
| 接口宏 | `bazel/macros/rosidl.bzl` | ✅ `ros2_interface_library`、`rosidl_system_typesupport_linkopts` |
| `drdds` | `ros/src/drdds/BUILD.bazel` | ✅ C++ / Python 导入 |
| `robot_control` | `ros/src/robot_control/BUILD.bazel` | ✅ C++ / Python 导入 |
| `robot_model` | `ros/src/robot_model/BUILD.bazel` | ✅ C++ / Python 导入 + 纯 C++ core |

### M2 纯算法模块

| 模块 | 来源 | Bazel target | 测试 |
| --- | --- | --- | --- |
| `modules/geometry` | planner 的 grid/types/path2d/cost_field | `//modules/geometry:geometry` | 2 |
| `modules/costmap_core` | `costmap_2d` 的 costmap | `//modules/costmap_core:costmap_core` | 1 |
| `modules/esdf_core` | `esdf` 的 EDT | `//modules/esdf_core:esdf_core` | 1 |
| `modules/planner_core` | planner 的 search/path_check/distance_field/smoother/footprint | `//modules/planner_core:planner_core` | 5 |
| `modules/mppi_core` | mppi 的 trajectory_utils/esdf_costmap | `//modules/mppi_core:mppi_core` | 2 |
| `modules/path_ops` | 路径窗口/长度/到达判定 | `//modules/path_ops:path_ops` | 1 |

其他 M2 变更：

- `third_party/native/native_repo.bzl`：按 `ORION_SYSROOT` 生成
  `@orion_native//:{eigen,opencv,pcl,ceres,gtsam,octomap,boost,openssl,libzip,...}`
  链接 target；头文件搜索路径由 `.bazelrc`（x86）和交叉工具链（arm64）注入。
- `ros_cc.BUILD` 修正 Jazzy 的实际情况：
  `nav2_core` 为 interface-only（无 `.so`）、`nav2_util` 实际库名是
  `libnav2_util_core.so`、`pluginlib` 为 header-only。
- `path_ops` 已接入 `local_planner_node` 的路径窗口选择和 `goal_checker` 的到达判定，
  不再是只建 target 的占位模块。
- 每个模块同时保留 `BUILD.bazel` 与薄 `CMakeLists.txt`；colcon 仍可编译。

x86 全量测试：

```bash
bazel test --config=x86 --config=unit --nocache_test_results //...
```

结果：**45/45 通过**（M0 smoke + M1 接口 + M2 模块 + M3 包测试）。

colcon/CMake 回归：

```bash
colcon build --packages-up-to planner \
  --build-base /tmp/orion-colcon/build \
  --install-base /tmp/orion-colcon/install \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DPython3_EXECUTABLE=/usr/bin/python3
```

- `robot_control`、`robot_model`、`esdf`、`nav2_mppi_planner`、`planner` 全部构建通过；
- `planner` 的 5 个 gtest、`esdf` 的 `test_edt`、`nav2_mppi_planner` 的 4 个 gtest 全部通过；
- `costmap_2d` 单独 CMake 构建 + `test_costmap` 通过。

arm64：

- 使用临时 sysroot 交叉编译 `//modules/geometry:geometry` 和
  `//modules/planner_core:planner_core`，产物确认为
  `ELF 64-bit LSB shared object, ARM aarch64`；
- `//modules/...` 的 arm64 analysis 通过；
- `costmap_core`/`mppi_core` 的完整链接需要真实 arm64 PCL/OpenCV/ROS 库；
  临时 sysroot 里是 x86 库，链接会被 ld 正确拒绝。真实链接由 CI 的
  sysroot job 覆盖。

### M3 ROS 节点（进行中）

| 包 | Bazel target | 状态 |
| --- | --- | --- |
| `costmap_2d` | `//ros/src/costmap_2d:costmap_2d_node` | ✅ x86 构建通过 |
| `esdf` | `//ros/src/esdf:esdf_node` | ✅ x86 构建通过 |
| `planner` | `//ros/src/planner:planner_node` | ✅ x86 构建通过 |
| `occupancy_map_2d` | `//ros/src/occupancy_map_2d:occupancy_map_2d_node` + `:test_grid` | ✅ x86 构建/测试通过 |
| `filter` | `//ros/src/filter:filter_node` + `:filter_core` + 5 个 gtest | ✅ |
| `ground_segmentation` | `//ros/src/ground_segmentation:ground_segmentation_node` + core + gtest | ✅ |
| `nav2_mppi_planner` | `local_planner_nav2`、ESDF layer 插件 `.so`、`test_goal_checker` | ✅ x86 构建/测试通过 |
| `robot_control` | `control_node` + `robot_control_core` + 3 个 gtest | ✅ |
| `robot_model` | `robot_model_node` + `robot_model_core` + gtest | ✅ |
| `nav_web` | `nav_web` + `nav_web_core` + 6 个 gtest | ✅ 新增 `/api/health`、`/api/version` |
| `relocalization` | `relocalization_node` + core + gtest | ✅ small_gicp/PCL |
| `point_lio_backend` | `point_lio_backend_node` + core + 7 个 gtest | ✅ GTSAM/PCL/small_gicp |
| `bringup` | `map_watchdog` + launch/config/rviz data | ✅ |
| `m20_hardware` | `m20_bridge`、`m20_native_bridge` | ✅ |
| `astrall_hardware` | `astrall_cmd_vel_mux` + 2 个 gtest | ✅ 厂商 SDK bridge 仍 opt-in |
| `mid360_driver` | `libmid360_driver.so`（C++20 组件库） | ✅ |
| `point_lio_ros2` | `pointlio_mapping` | ✅ OpenMP/PCL |

`//...` 全量构建 61 个 target 通过；节点仍使用
`ros2_cc_binary` 的 runfiles 启动器，config/launch 通过 `data` 进 runfiles。

`occupancy_map_2d` 的测试原本与默认“多次命中 + 时间确认”参数不一致；
在测试 `makeParams()` 中显式设为 `occupied_confirm_min_hits=1`、
`occupied_confirm_sec=0`，让单帧用例保持原意，CMake 与 Bazel 均通过。

本轮新增的 M3 包覆盖感知后端、重定位、硬件桥、激光驱动与 LIO；`small_gicp`
由 `@orion_native` 从 `/opt/ros/jazzy/opt/small_gicp_vendor` 复制头文件并链接，
运行时通过 rpath 指向板端同一路径。GTSAM 需要 `-ltbb`；`point_lio_ros2`
在没有 CMake 注入 `ROOT_DIR` 时使用 `laserMapping.cpp` 内的 `/tmp/orion_pointlio/`
回退（后续由部署 profile 注入真实数据目录）。

`nav_web` 已加入部署健康检查所需路由：

- `GET /api/health`：`ok/status/version/uptime_sec`
- `GET /api/version`：`name/version`

路由测试在不启动 ROS 的情况下构造 `Routes(nullptr, ...)` 并验证这两个接口。

本轮还修正了 Jazzy 的 ROS 桥细节：消息 `_cc` target 需要
`@ros_jazzy//:rosidl_runtime_c` + `ros_headers`；`tf2_geometry_msgs`、
`pcl_conversions` 在 Jazzy 是 header-only，不能链接 `-l...`；`rclcpp`
需要 `-llibstatistics_collector`。

## 2. 关键实现说明

### 2.1 Jazzy 的 include 布局

ROS 2 Jazzy 有两种 include 根：

- `include/<pkg>/<pkg>/...`（rclcpp、tf2、message_filters、消息包等）
- `include/<pkg>/...`（nav2_core 等）

`jazzy_repo.bzl` 在仓库求值时扫描 `<prefix>/include`，自动生成
`_INCLUDE_ROOTS`，避免在 BUILD 文件里逐个包手写。`ros_headers` target 再把
所有头文件声明为输入，覆盖 `fastcdr`、introspection 等生成头文件。

### 2.2 生成的 typesupport 库

每个接口包生成 6 个 `.so`：

- `lib<pkg>__rosidl_typesupport_fastrtps_c.so`
- `lib<pkg>__rosidl_typesupport_fastrtps_cpp.so`
- `lib<pkg>__rosidl_typesupport_introspection_c.so`
- `lib<pkg>__rosidl_typesupport_introspection_cpp.so`
- `lib<pkg>__rosidl_typesupport_c.so`（data）
- `lib<pkg>__rosidl_typesupport_cpp.so`（data）

前 4 个通过 `cc_import` 作为 DT_NEEDED 链接，SONAME 与 `dlopen()` 名称一致；
dispatch map 在运行时直接命中已加载的库。C/C++ dispatch 代码静态进入
`_core`，避免每个消费者重复链接。

### 2.3 交叉工具链与原生库

- 交叉编译器使用宿主 clang-18（`--target=aarch64-linux-gnu`）；
- sysroot 来自 `ORION_SYSROOT`（`--config=arm64` 默认
  `/opt/orion/sysroot/arm64`）；
- 工具链自动加入 sysroot 的 C++/系统头、Eigen/OpenCV/PCL/VTK 头，
  `cxx_builtin_include_directories` 与 `-isystem` 同步，避免 Bazel 的
  include 校验报 “outside of execution root”；
- x86 由 `.bazelrc` 注入 `/usr/include/{eigen3,opencv4,pcl-1.14,vtk-9.1}`；
- `@orion_native` 只负责 `-L` 和 `-l`，避免复制/软链系统头文件；
- `arm64` 的 C++ compile/link 使用 `local` 策略，sysroot 在 workspace 外；
  genrule 仍走沙箱。

### 2.4 colcon 兼容

模块通过 `add_subdirectory()` 被原 ROS 包引用：

- `planner` → `modules/planner_core` → `modules/geometry`
- `costmap_2d` → `modules/costmap_core`
- `esdf` → `modules/esdf_core`
- `nav2_mppi_planner` → `modules/mppi_core`

原包只保留节点/插件与安装规则；M6 前旧包名、launch、配置、安装前缀都不变。

## 3. 与方案的有意差异

| 方案 | 实际 | 原因 |
| --- | --- | --- |
| `.bazelversion=8.4.1`，依赖 bazelisk | 保留 8.4.1；本机用解包的 `bazel-8.4.1` 验证 | apt 的 `bazel` wrapper 只认 `/usr/bin/bazel-8.4.1`；CI 用 bazelisk |
| 交叉工具链 bin 目录固定 cross clang | 使用宿主 clang-18 + sysroot | 减少一套 toolchain 分发；与 Jazzy sysroot 对齐 |
| `--config=arm64` 默认沙箱 | C++ action 用 local | sysroot 在 workspace 外，沙箱不可见 |
| Python 绑定含 C 扩展 | 先生成并测试纯 Python import；C 扩展待补 | 需要按架构编译 numpy/libpython 扩展，放到后续 PR |
| `third_party/native/*.BUILD` | 一个 repo rule + 链接 target | 系统头直接由编译器搜索；避免复制 200MB Boost 头 |
| 不使用 `bazel-*` convenience symlink | 已关闭 | 仓库根目录保持干净；用 `bazel info bazel-bin` |

## 4. 已知限制

1. 不带 `ORION_SYSROOT` 的 `--config=arm64` 会在 ROS 仓库求值阶段报错；
   这是有意的（方案 §3.3：一次调用对应一个 sysroot）。
2. x86 与 arm64 切换会重新求值 `@ros_jazzy`/工具链仓库；本地建议使用独立
   `--output_base`。
3. Python 消息可以 import，但构造消息仍需 `<pkg>_s__rosidl_typesupport_c`
   C 扩展；在 M1 后续 PR 补齐。
4. `MODULE.bazel.lock` 已生成，应提交以固定依赖图。
5. 本地如遇 GitHub release 下载超时，可用 `--distdir` 或代理；不要提交
   个人 `.bazelrc.user`。
6. M2 模块已全部抽取；尚未在真实 arm64 原生 runner 上跑 gtest。

### M5 部署（新）

| 项 | 文件 | 状态 |
| --- | --- | --- |
| 构建目标 | `remote/build_targets.yaml`、`remote/deploy_targets.yaml` | ✅ |
| 交叉构建 | `remote/cross/build_cross.sh`、`remote/build_remote.sh` | ✅ 本地 dry-run |
| 打包 | `remote/package_orion.sh`（colcon/bazel） | ✅ nuc x86 实包 93 MB |
| 依赖检查 | `remote/collect_orion_libs.sh` | ✅ 32 个 ELF，0 missing |
| 部署 | `remote/deploy_to_boards.sh` | ✅ dry-run；rsync + manifest + activate + autostart |
| 板端启动 | `remote/orion/{env.sh,run.sh}.template`、`exe.list` | ✅ 本地 `run.sh` 启停验证 |
| release | `tools/orion_env/orion-env`、`/opt/orion/{release,current}` | ✅ 脚本落盘 |
| OTA | `remote/package_ota.sh`、`remote/ota_install.sh` | ✅ nuc zip 11 MB |
| 自启 | `remote/launch_autostart.sh` | ✅ systemd 单元 dry-run |
| 首次初始化 | `remote/setup_board_first_boot.sh` | ✅ 脚本落盘 |

本地验证：

```bash
./remote/package_orion.sh --board nuc --source bazel --version test
./remote/collect_orion_libs.sh --artifact nuc
./remote/package_ota.sh --board nuc --tag test
./remote/deploy_to_boards.sh --board nuc --release test --activate --autostart enable --dry-run
ORION_DATA_DIR=/tmp/orion-data ORION_PROFILE= ./deploy/nuc/orion/run.sh
```

## 5. 下一步

| 阶段 | 工作 |
| --- | --- |
| M2 收尾 | 补 arm64 真实 sysroot 链接与 arm64 原生 runner gtest 验证 |
| M1 收尾 | Python C 扩展（numpy/libpython，按 arch）、srv/action 支持评估 |
| M3 | 已落 17 个包/节点；剩余 `sim`（gz 插件，x86-only）与 `astrall_bridge` 厂商 SDK 路径 |
| M4（可选） | `clients/web` demo 打包：`--client web`、包内 Node、healthz/readyz；不阻塞核心 |
| M5 | ✅ 已完成；待真实板端联调（NUC/RK3588/Orin） |
| M6 | `just` 默认切 Bazel；删除旧 systemd/脚本/deps；默认入口改为 `run.sh` |

## 6. 复现命令

```bash
# x86（需要系统 ROS 2 Jazzy、bazelisk / bazel 8.4.1、PCL/OpenCV/Ceres 等）
bazel test  --config=x86 --config=unit //...
bazel build --config=x86 //bazel/smoke:rclcpp_smoke
bazel run   --config=x86 //bazel/smoke:rclcpp_smoke

# 查看产物路径（不再有 bazel-bin 软链）
bazel info bazel-bin --config=x86

# arm64 交叉（先导出 sysroot）
docker/sysroot/export.sh
bazel build --config=arm64 //bazel/... //modules/...

# arm64 原生（板端）
bazel test --config=arm64_native --config=unit //...
```
