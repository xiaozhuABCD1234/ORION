# ORION 部署层（remote/）

`remote/` 同时承载两种入口：

- **M5 发布流程（cyan 同构）**：`build_targets.yaml` / `deploy_targets.yaml` /
  `package_orion.sh` / `deploy_to_boards.sh` / release/current / `DEPLOY_MANIFEST.toml` / OTA。
- **迁移期 systemd 入口**：`install-systemd.sh` + `scripts/run_*.sh`，用于当前 colcon 工作区。

两者共用同一棵 `orion/` 布局，最终以 M5 流程为准。

## 快速开始

```bash
# 0) 新板首次初始化（ROS 依赖、orion 用户、/var/lib/orion、docker）
sudo ./remote/setup_board_first_boot.sh --user orion

# 1) 构建并打包一块板
./remote/cross/build_cross.sh --board rk3588 --package
# 或只打包当前 install/
./remote/package_orion.sh --board nuc --source colcon

# 2) dev 部署 + 开机自启
./remote/deploy_to_boards.sh --board nuc --build --autostart enable

# 3) 版本化发布并激活
./remote/deploy_to_boards.sh --board rk3588 --release v1.2.3 --activate --autostart enable

# 4) OTA
./remote/package_ota.sh --board rk3588 --tag v1.2.3
# 板端：bash install.sh --activate
```

## 产物布局

```text
deploy/<artifact>/
├── orion/
│   ├── bin/                 # 节点可执行文件
│   ├── lib64/               # typesupport、插件、第三方 .so
│   ├── share/               # ament index / launch / config / urdf
│   ├── config/              # board.env + visualization
│   ├── clients/web/         # 仅 --client web
│   ├── env.sh
│   ├── run.sh
│   ├── exe.list
│   └── DEPLOY_VERSION
└── ...
```

板端：

```text
/opt/orion/
├── release/<tag>/orion/...   不可变发布
└── current -> release/<tag>

~/orion_deploy/orion/...      dev 部署
```

- `DEPLOY_VERSION` 在构建机写入。
- `DEPLOY_MANIFEST.toml` 在板端 **rsync 成功后最后写入**；缺失时 `run.sh` 拒绝启动。
- release 还有 `.release_tag`；`run.sh` 要求 `/opt/orion/current` 指向该 release。
- 激活：`deploy_to_boards.sh --release TAG --activate` 或板端
  `tools/orion_env/orion-env switch TAG`。
- 回滚：`orion-env rollback`（选最近一个非 current 的 release）。

## 脚本

| 文件 | 作用 |
| --- | --- |
| `build_targets.yaml` | 要构建的 board / platform / profile |
| `deploy_targets.yaml` | 板端 host、user、profile、release 根、dev 目标 |
| `build_cross.sh` | x86/arm64 构建；`--package` 后落 `deploy/` |
| `build_remote.sh` | 在 ARM 编译主机执行（`ORION_BUILD_HOST`） |
| `package_orion.sh` | 组 `orion/` 产物；`--source colcon|bazel`、`--client web` |
| `collect_orion_libs.sh` | ELF 依赖检查；`--bundle` 收集自定义 .so |
| `deploy_to_boards.sh` | rsync + manifest + release/activate + autostart |
| `package_ota.sh` / `ota_install.sh` | OTA zip 与板端安装 |
| `launch_autostart.sh` | 注册 `orion_autostart_<name>.service` |
| `setup_board_first_boot.sh` | 板端首次依赖、用户、数据目录、docker |
| `orion/{env.sh,run.sh}.template`、`exe.list` | 板端运行时 |
| `install-systemd.sh`、`scripts/run_*.sh` | 迁移期 systemd 入口 |

`deploy_targets.local.yaml` 覆盖 IP/用户，不提交。

## `orion-env`

```bash
sudo tools/orion_env/orion-env status
sudo tools/orion_env/orion-env list
sudo tools/orion_env/orion-env switch v1.2.3
sudo tools/orion_env/orion-env rollback
```

`ORION_INSTALL_ROOT` 可改默认 `/opt/orion`。

## 开机自启

```bash
sudo remote/launch_autostart.sh --workspace /opt/orion/current --enable
sudo remote/launch_autostart.sh --workspace /opt/orion/current --status
sudo remote/launch_autostart.sh --workspace /opt/orion/current --disable
```

`deploy_to_boards.sh --autostart enable` 会在板端自动完成同一动作。release 未激活时
不要启用自启（脚本会拒绝）。

## 迁移期 systemd

```bash
just deploy deps --check
just deploy check
just deploy install-systemd-check
sudo remote/install-systemd.sh "$USER"
just deploy start
just deploy status
```

| 端口 | 绑定 | 进程 |
| --- | --- | --- |
| `18090` | `0.0.0.0` | demo 客户端（Nitro） |
| `18091` | `127.0.0.1` | `nav_web` REST/WS |
| `18092` | 容器 | Lichtblick |
| `8765` | 可配置 | Foxglove bridge |

## 环境变量

`env.sh` 先 source `/opt/ros/jazzy/setup.bash`，再叠加：

1. `orion/config/board.env`（打包时按板生成）
2. `/etc/orion/orion-board.env`
3. `/etc/orion/orion-nav.env`
4. `/etc/orion/orion-web.env`（仅 demo 客户端）

| 变量 | 默认 | 说明 |
| --- | --- | --- |
| `ORION_DATA_DIR` | `/var/lib/orion` | 录包/地图/运行数据 |
| `NAV_WEB_BAGS` / `NAV_WEB_MAPS` | `$ORION_DATA_DIR/{bags,maps}` | `nav_web` 数据目录 |
| `NAV_WEB_PORT` | `18091` | 后端端口（仅回环） |
| `NAV_STACK_CHASSIS` | 板 profile | `astrall` / `m20` |
| `NAV_STACK_PROFILE` | 空 | 标定 YAML；空则跳过导航栈 |
| `NAV_STACK_RELOCALIZATION` | `0` | 先验地图重定位开关 |
| `WEB_PORT` | `18090` | demo 客户端端口 |
| `NAV_BACKEND` | `http://127.0.0.1:18091` | Nitro 反代目标 |

## 迁移说明

- 旧 `deploy/` 已改名 `remote/`；旧 `nav-ws/` 已收敛为 `ros/src/` + `modules/`。
- 旧 `/etc/orion/nav-ws.env` 改名 `/etc/orion/orion-nav.env`。
- 旧 `nav-ws/scripts/` 的部署脚本已删除；离线工具在 `tools/scripts/`。
- `clients/web` 是 demo，只有 `--client web` 才进发布包。
