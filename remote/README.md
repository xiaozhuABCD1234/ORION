# ORION 部署层（remote/）

当前 `remote/` 是迁移期的部署入口：colcon 产物 + systemd 单元 + 启动包装。
M5 会在此基础上接入 cyan 风格的 `build_targets.yaml` / `deploy_targets.yaml` /
`package_orion.sh` / `deploy_to_boards.sh` / OTA / release 激活；在此之前保持可回退。

## 快速开始

```bash
just deploy deps --check          # 检查依赖
just deploy deps                  # 安装缺失依赖（sudo）
just deploy check                 # 文件、语法、单元渲染、依赖自检
just deploy install-systemd-check # 只渲染单元
sudo remote/install-systemd.sh "$USER"
just deploy start                 # nav-web@ + orion-web@ + Lichtblick
just deploy status
```

## 目录

| 路径 | 说明 |
| --- | --- |
| `remote/install-deps.sh` | 系统依赖检查/安装 |
| `remote/install-systemd.sh` | 渲染并安装 systemd 单元 |
| `remote/scripts/run_*.sh` | 启动包装：`nav_web`、导航栈、先验地图、demo 客户端 |
| `remote/systemd/` | `nav-web@`、`nav-stack@`、`nav-prior-map@`、`orion-web@`、`orion-lichtblick` |
| `remote/justfile` | 部署任务入口（根 `justfile` 的 `deploy` 配方转发到这里） |
| `config/visualization/` | Lichtblick 默认布局 |

单元里的 `@ORION_ROOT@`、`@NAV_WS_DIR@` 在 `install-systemd.sh` 执行时替换为
当前仓库实际路径；仓库根就是 colcon 工作区。

## 端口与进程

| 端口 | 绑定 | 进程 | 内容 |
| --- | --- | --- | --- |
| `18090` | `0.0.0.0`（`WEB_HOST`） | `orion-web@<user>` → `node .output/server/index.mjs` | demo 页面 + `/nav-api/**` + `/nav-ws/state` |
| `18091` | `127.0.0.1` | `nav-web@<user>` | `nav_web` REST/WS 后端 |
| `18092` | 容器 | `orion-lichtblick` | 自托管 Lichtblick |
| `8765` | 可配置 | 导航 launch | Foxglove bridge |

`nav_web` 只监听回环；对外页面与代理由 `clients/web/console` 的 Nitro 提供。

## 构建 demo 客户端

```bash
just deploy web-build
# 或
cd clients/web && npm ci && npm run build
```

要求 Node ≥ 20.19。`.output` 不存在时 `orion-web@` 启动失败，但核心导航不受影响。

## 无目标机时的验证

```bash
just deploy check
just deploy install-systemd-check
bash -n remote/*.sh remote/scripts/*.sh
systemd-analyze verify remote/systemd/*.service 2>/dev/null || true
```

## systemd 安装与启用

```bash
sudo remote/install-systemd.sh "$USER"
sudo systemctl daemon-reload
sudo systemctl enable --now nav-web@"$USER"
sudo systemctl enable --now orion-web@"$USER"
sudo systemctl enable --now orion-lichtblick
```

### 上位机重启导航栈

`/etc/orion/orion-nav.env`：

```bash
NAV_STACK_CHASSIS=m20
NAV_STACK_PROFILE=/etc/orion/m20-calibration.yaml
```

`NAV_STACK_CHASSIS` 也可设为 `astrall`。M20 默认使用原生 `/NAV_CMD`，需要 SDK 后端时设置
`NAV_STACK_M20_BACKEND=sdk`。

### 先验地图重定位

```bash
NAV_STACK_RELOCALIZATION=1
NAV_STACK_RELOCALIZATION_PARAMS=$ORION_ROOT/PCD/relocalization_indoor.yaml
NAV_STACK_REQUIRE_RELOCALIZATION=1
```

`NAV_STACK_RELOCALIZATION_PARAMS` 内含 `map.path`，指向先验 PCD；
`NAV_STACK_REQUIRE_RELOCALIZATION=1` 表示配准成功前不发布导航用的 `map` TF。

## 环境变量

`nav-web@` 与 `nav-stack@`/`nav-prior-map@` 读取 `/etc/orion/orion-nav.env`；
`orion-web@` 读取 `/etc/orion/orion-web.env`。

| 变量 | 默认 | 服务 | 说明 |
| --- | --- | --- | --- |
| `NAV_WS_DIR` | `$ORION_ROOT` | `nav-web@` | ROS 工作区根（colcon 的 `build/install` 所在处） |
| `NAV_WEB_PORT` | `18091` | `nav-web@` | 后端端口（固定绑 `127.0.0.1`） |
| `NAV_WEB_MAP_FRAME` / `NAV_WEB_BASE_FRAME` | `map` / `base_footprint` | `nav-web@` | 坐标帧 |
| `NAV_WEB_CHASSIS_ENABLED_TOPIC` | `/astrall/enabled` | `nav-web@` | 底盘速度使能状态；M20 设为 `/m20/enabled` |
| `NAV_WEB_CHASSIS_ENABLE_SERVICE` | `/astrall/enable` | `nav-web@` | 底盘速度使能服务；M20 设为 `/m20/enable` |
| `NAV_WEB_BAGS` / `NAV_WEB_MAPS` | `bags` / `PCD/web` | `nav-web@` | 录包与存图目录（相对 `NAV_WS_DIR`） |
| `ORION_WEB_DIR` | `$ORION_ROOT/clients/web` | `orion-web@` | demo 客户端根目录 |
| `WEB_HOST` | `0.0.0.0` | `orion-web@` | Nitro 监听地址 |
| `WEB_PORT` | `18090` | `orion-web@` | Nitro 对外端口 |
| `NAV_BACKEND` | `http://127.0.0.1:18091` | `orion-web@` | Nitro 反代目标 |
| `ORION_WEB_DATA` | `$ORION_WEB_DIR/.data` | `orion-web@` | 云台配置等运行时数据 |
| `LICHTBLICK_PORT` / `FOXGLOVE_PORT` | `18092` / `8765` | `orion-web@` | 可视化端口 |
| `NAV_PRIOR_MAP_DIR` | `$NAV_WS_DIR/PCD` | `nav-prior-map@` | 先验地图目录 |

## 迁移说明

- 旧 `deploy/` 已改名 `remote/`；旧 `nav-ws/` 已收敛为 `ros/src/` + `modules/`，
  colcon 在仓库根运行（`build/`、`install/`、`log/`）。
- 旧 `web/` 已移到 `clients/web/`；默认不进入核心发布包。
- 旧 `/etc/orion/nav-ws.env` 改名为 `/etc/orion/orion-nav.env`；升级时迁移文件后
  `systemctl daemon-reload`。
- 旧 `nav-ws/scripts/` 下的部署脚本已删除；离线工具在 `tools/scripts/`。
