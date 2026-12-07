# 开发与贡献规范 (Contributing Guidelines)

本文档定义 ORION 的工程边界、代码归属、配置约定、部署口径与提交前检查标准。
提交信息模板见 [.gitmessage](.gitmessage)，分支名、提交信息与文件约束由 `.githooks/` 校验。

---

## 1. 仓库边界与提交归属

ORION 是“核心单仓 + 客户端子仓”的结构：

| 路径 | 归属 | 内容 |
| --- | --- | --- |
| `bazel/`、`third_party/` | 本仓库 | 构建规则、平台、工具链、ROS/native 桥 |
| `modules/` | 本仓库 | 纯算法（无 ROS 依赖）与 `ros2_launcher` |
| `ros/src/` | 本仓库 | ROS 2 包：节点、接口、插件、`nav_web` |
| `platform/` | 本仓库 | 板级适配（astrall、m20） |
| `remote/`、`config/`、`docker/` | 本仓库 | 构建、打包、部署、OTA、运行配置 |
| `clients/web/` | submodule `web-console` | demo 上位机（Nuxt），业务提交在子仓 |
| `clients/` 其他目录 | 本仓库 | 客户端契约与后续客户端 |

- `clients/web` 是唯一子模块；`nav-ws` 已收敛进主仓，不再有 `nav-ws/` 前缀。
- 核心业务改动直接在主仓提交；`clients/web` 的页面、组件、SDK 改动在其子仓提交并推送，
  再回主仓更新 gitlink。克隆用 `git clone --recurse-submodules`。
- 新增功能先判断归属：算法进 `modules/`；ROS 适配、launch、参数进 `ros/src/`；
  板级硬件进 `platform/`；客户端只依赖 `nav_web` 的 REST/WS 契约。
- 主仓一个提交只做一件事；跨仓改动分别在主仓与子仓提交。

---

## 2. 环境与构建

### 2.1 ROS 2 工作区（Jazzy）

依赖安装统一走部署层：

```bash
just deploy deps --check   # 只检查
just deploy deps           # 安装缺失依赖（内部 sudo）
```

```bash
just build          # colcon，源码在 ros/src
just test           # 单元/集成测试，默认跳过 lint
just test-lint      # 仅 lint
just build-bazel    # Bazel，默认 x86_64
just test-bazel
just sim            # Gazebo 仿真全栈
just sim-only       # 只起 Gazebo 场景
just run            # 真机 SLAM 全栈
```

Bazel 版本固定在 `.bazelversion`；`tools/bazel` 优先使用 bazelisk，其次本机
`bazel-8.4.1`。不到处写 `bazel` 的完整路径。

### 2.2 demo 客户端（Node.js ≥ 20.19）

`clients/web` 是一个 Nuxt 4 npm workspace（`console` + `hik-ptu-web-sdk`）。
它**不在 Bazel 图内**，也不阻塞核心发布：

```bash
just deploy web-build   # 或 cd clients/web && npm ci && npm run build
cd clients/web && npm run dev
npm run test
npm run typecheck
```

### 2.3 部署层

部署入口是 `remote/`：

```bash
just deploy check
just deploy install-systemd <user>
just deploy start
just deploy status
```

前置条件是已构建的 ROS 工作区（`install/setup.bash`）与可选的 demo 客户端
（`clients/web/console/.output`）。命令与变量见 [remote/README.md](remote/README.md)。

---

## 3. 目录组织与脚本边界

- **`remote/scripts/` 只放启动包装**：加载 ROS 环境、定位后端、转交参数，不复制业务逻辑。
- **不新增一次性脚本**：诊断、验证、契约检查写成 `modules/`/`ros/src/` 的 gtest 或
  `just` 配方；离线工具放 `tools/scripts/`。
- **安装入口唯一**：系统依赖只由 `remote/install-deps.sh` 安装，systemd 单元只由
  `remote/install-systemd.sh` 安装；新增单元同步更新脚本与 `remote/README.md`。
- 客户端页面放 `clients/web/console/app/pages/`；可复用能力放
  `clients/web/hik-ptu-web-sdk/src/`，不要在页面复制 SDK 逻辑。
- `ros/src/nav_web` 只留 C++（rclcpp/Beast）后端与 ROS 适配，不托管网页、不拉起前端进程。
- `modules/` 不得出现 `rclcpp`、消息头、ROS 日志。

---

## 4. 配置、参数与路径

- **路径由安装脚本渲染**：单元中的 `@ORION_ROOT@`、`@NAV_WS_DIR@` 在
  `remote/install-systemd.sh` 执行时替换，禁止写死 `/home/<user>/...`。
- **运行参数走环境变量**：`nav-web@` 读取 `/etc/orion/orion-nav.env` 的 `NAV_*`；
  `orion-web@` 读取 `/etc/orion/orion-web.env` 的 `WEB_*`、`NAV_BACKEND`、`ORION_WEB_DATA`。
  变量表见 `remote/README.md`，新增变量必须同时写默认值与文档。
- **端口**：Web 控制台（Nitro）对外 `18090`；`nav_web` 只监听 `127.0.0.1:18091`；
  Lichtblick `18092`；Foxglove `8765`。改端口时同步 systemd、脚本与文档。
- **单元依赖**：`orion-web@`、`nav-prior-map@` 依赖同名用户的 `nav-web@`；启动顺序
  先 `nav-web@` 后 `orion-web@`，停止相反。

---

## 5. 资产与运行时数据

- 点云地图、先验地图与录包属于运行时数据，不入库：`PCD/`、`bags/`、`build/`、
  `install/`、`log/` 均已忽略。
- 必须入库的二进制资产交由 Git LFS 管理；`.gitattributes` 已标记 `.pcd`、`.db`、`.bag`、
  图片与压缩包。
- 提交前检查 `git status`，确认没有误加 `*.bag`、`*.pcd`、`*.db3`、`node_modules/`、
  `__pycache__/`。

---

## 6. 文档规范

- 使用者说明进 `README.md` 或 `remote/README.md`；架构与迁移进 `docs/`。
- 改动行为、默认值、目录结构或命令时，在同一次提交内更新文档。
- 命令必须可直接复制；路径用相对路径或 `$ORION_ROOT`，不写个人绝对路径。
- 不提交实验报告、临时笔记、备份文件与截图草稿。

---

## 7. 提交信息与 Git 钩子（必需）

```bash
git config core.hooksPath .githooks
git config commit.template .gitmessage
chmod +x .githooks/*
```

格式 `<type>(<scope>): <subject>`：

- `type` ∈ `feat fix perf docs style refactor test build ci chore revert merge`
- `scope` 白名单：`repo docs hooks ci deps workspace ros modules platform remote clients web deploy`
- `subject` 中文简述、显示宽度 ≤ 72、结尾不加句号
- 标题与正文之间空一行，正文每行 ≤ 100
- 破坏性改动在 type/scope 后加 `!`，正文说明迁移方式

分支名：`main` / `develop` / `release/<版本>` / `<type>/<描述>`。规则在
`.githooks/lib.sh`。

`pre-commit` 拦截构建产物、超过 5 MB 的单文件、冲突标记与无 `.gitmodules` 的 gitlink。

---

## 8. 提交前检查

| 改动 | 必跑 |
| --- | --- |
| `bazel/`、`third_party/`、`modules/`、`ros/src/` | `just build-bazel`；`just test-bazel`；涉及 colcon 时 `just build && just test` |
| `remote/`、`.githooks/`、`docs/` | `just deploy check`；`bash -n remote/*.sh remote/scripts/*.sh`；`systemd-analyze verify` |
| `ros/src/nav_web` | `just build --packages-select nav_web`；`just test-bazel //ros/src/nav_web/...` |
| `clients/web` | `just deploy web-build`；`npm run test`；`npm run typecheck`；SDK 改动加 `npm run check --workspace hik-ptu-web-sdk` |

补充：

- systemd 改动后用 `systemd-analyze verify` 检查，并确认 `%i`、`After=`、`Requires=`。
- 部署脚本改动先用 `just deploy install-systemd-check` 渲染，再在可回退环境执行
  `sudo remote/install-systemd.sh <user>`。
- 不得只靠 `--no-verify` 提交；推送前用正常流程复验。

---

## 9. 部署变更与兼容

- 单元拆分/改名属于破坏性变更：README 必须给出 `systemctl disable --now`、删除旧单元、
  重新安装的迁移步骤。
- 旧 `/etc/systemd/system/` 单元与 `nav-ws/scripts/` 下的部署脚本已移除；新改动只落在
  `remote/`。`tools/scripts/fuse_maps.py` 是离线地图工具，不属于部署层。
- 影响真机安全的改动（急停 `/estop`、SDK 控制权 `/astrall/enable`、底盘桥接）必须在
  `remote/README.md` 或 `ros/README.md` 写明操作顺序与回退方式。
