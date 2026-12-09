# 开发与贡献规范 (Contributing Guidelines)

本文档定义 ORION 主仓库的工程边界、代码归属、配置约定、部署口径与提交前检查标准。
提交信息模板见 [.gitmessage](.gitmessage)，分支名、提交信息与文件约束由 `.githooks/` 强制校验。

---

## 1. 仓库边界与提交归属

ORION 是“主仓库 + 两个独立子仓库”的结构，**业务代码不在主仓库提交**：

| 路径 | 归属 | 提交内容 |
| --- | --- | --- |
| 根目录 | 本仓库 | `README.md`、`CONTRIBUTING.md`、`docs/`、`.githooks/`、工作区级配置 |
| `deploy/` | 本仓库 | systemd 单元、启动包装脚本、装机文档 |
| `nav-ws/` | submodule `nav-ws` | ROS 2 导航内核：包、launch、测试、`just` 配方 |
| `web/` | submodule `web-console` | Web 控制台：导航 + 相机/云台的单一 Nuxt 应用与 SDK |

- `nav-ws/` 与 `web/` 以 submodule 形式纳入主仓库，主仓库只记录它们指向的 commit；
  业务改动仍在子仓库内提交并推送，然后回主仓库更新 gitlink。克隆时用
  `git clone --recurse-submodules`，或克隆后执行 `git submodule update --init --recursive`。
  `pre-commit` 会拦截没有 `.gitmodules` 的 gitlink。
- 新增功能先判断归属：导航算法、ROS 节点、launch 进 `nav-ws/`；页面、组件、SDK 进 `web/`；
  开机自启、路径渲染、运行环境进 `deploy/`；跨仓库说明与规约进 `docs/`。
- 主仓库一个提交只做一件事；跨仓库改动请在各自仓库分别提交，不要在主仓库“顺带”带上子仓库文件。

---

## 2. 环境与构建

### 2.1 nav-ws（ROS 2 Jazzy）

依赖安装统一走部署层，不在子仓库重复维护 apt 命令：

```bash
just --justfile deploy/justfile deps --check # 只检查
just --justfile deploy/justfile deps         # 安装缺失依赖（内部 sudo）
```

GTSAM：Ubuntu 24.04 仓库有 `libgtsam-dev` 4.2，优先 apt；发行版无该包时再按
[deploy/README.md](deploy/README.md) 的说明源码装到 `/usr/local`。

构建、测试、运行统一走 `just`，不要自建构建脚本：

```bash
cd nav-ws
just hooks      # 启用 .githooks（克隆后执行一次）
just build      # colcon build，自动补 gz vendor 的 extra_cmake
just test       # 单元/集成测试，默认跳过 lint
just test-lint  # 仅 lint
just sim        # Gazebo 仿真全栈
just sim-only   # 只起 Gazebo 场景（不含 SLAM/导航栈），如 just sim-only world_file:=.bench/pcd_sim/<bag>/world.sdf
just run        # 真机 SLAM 全栈
```

### 2.2 web（单一 Nuxt 控制台，Node.js ≥ 20.19）

Web 控制台是**一个 Nuxt 4 应用** `web/console`（导航上位机与相机/云台控制台两个功能区），
统一使用 **Nuxt 4 + Pinia + Tailwind CSS v4 + TypeScript**（纯 SPA），由根 `npm` workspaces
统一管理依赖。Nitro 在 18090 对外服务页面，并把 `/nav-api/**`、`/nav-ws/state` 反代到
`nav_web`（127.0.0.1:18091）；产物 `.output/server/index.mjs` 由部署层 `djust web-build`
统一生成：

```bash
cd web && npm ci
npm run dev        # 本地联调（5173）
npm run build      # 或 djust web-build
npm run test       # 单元测试（vitest）
npm run typecheck  # 类型检查
```

`hik-ptu-web-sdk` 是控制台的本地依赖（workspaces 内），`predev` / `prebuild` / `pretest`
会先构建 SDK；单独改 SDK 时请在其目录执行 `npm run check`（type-check + oxlint + node test）。

### 2.3 部署层

部署层自带入口 `just --justfile deploy/justfile`，前置条件是已构建的 `nav-ws`
（C++ 后端随 colcon 构建安装）与已构建的 `web/console` Nitro 产物。命令、无目标机验证方式与
变量说明统一见 [deploy/README.md](deploy/README.md)，不在此重复。

---

## 3. 目录组织与脚本边界

- **`deploy/scripts/` 只放启动包装**：职责是加载 ROS 环境、定位后端可执行文件、转交参数，不得复制
  `nav-ws` 内的业务逻辑。业务逻辑改动应回到 `nav-ws/`。
- **不新增一次性脚本**：诊断、验证、契约检查写成 `nav-ws/` 的 `gtest`/`colcon test` 用例或 `just` 配方，
  不提交 `check_*.py`、`diagnose_*.sh` 之类的散落文件。`deploy/` 的脚本固定白名单：
  `install-deps.sh`、`install-systemd.sh`、`scripts/run_*.sh`；自检逻辑写在
  `deploy/justfile` 的 `check` 配方里，新增或改名必须同步 `deploy/justfile` 与 `deploy/README.md`。
- **安装入口唯一**：系统依赖只由 `deploy/install-deps.sh` 安装，systemd 单元只由
  `deploy/install-systemd.sh` 安装；新增单元时同步更新该脚本与 `deploy/README.md`。
- 页面放在 `web/console/app/pages/`；导航地图相关组件放在 `web/console/app/components/nav/`，
  云台/相机组件分别放在 `app/components/gimbal/`、`app/components/ptu/`；可复用能力放
  `web/hik-ptu-web-sdk/src/`，不要在页面里复制 SDK 逻辑。
- `nav-ws/src/nav_web` 只留 C++（rclcpp/Beast）后端与 ROS 适配，不得再放前端源码、构建产物，
  也不得托管网页或拉起前端进程；对外页面与 `/nav-api/**`、`/nav-ws/state` 反代由
  `web/console` 的 Nitro 层提供。

---

## 4. 配置、参数与路径

- **路径一律由安装脚本渲染**：单元中的 `@ORION_ROOT@`、`@NAV_WS_DIR@` 在
  `install-systemd.sh` 执行时替换为仓库实际位置，禁止在单元或脚本里写死 `/home/<user>/...`。
- **运行参数走环境变量**：`nav-web@` 通过 `EnvironmentFile=-/etc/orion/nav-ws.env`
  读取 `NAV_*`，`orion-web@` 通过 `EnvironmentFile=-/etc/orion/orion-web.env` 读取
  `WEB_*`、`NAV_BACKEND`、`ORION_WEB_DATA` 等；变量表见 `deploy/README.md`，
  新增变量必须同时写默认值与 README 表格。
- **端口不重复占用**：Web 控制台（Nitro）对外默认 `18090`；`nav_web` 只监听
  `127.0.0.1:18091`，由 Nitro 反代。改端口时同步 systemd、脚本与文档。
- **单元依赖关系**：`orion-web@` 与 `nav-prior-map@` 都依赖同名用户的 `nav-web@`，
  保持 `%i` 实例占位，不要改回非模板单元；启动顺序为先 `nav-web@` 后 `orion-web@`，
  停止顺序相反。

---

## 5. 资产与运行时数据

- 点云地图、先验地图与录包属于**运行时数据**，不入库：`nav-ws/PCD/`、`nav-ws/bags/`、
  `nav-ws/build/`、`nav-ws/install/`、`nav-ws/log/` 均已忽略。
- 必须入库的二进制资产交由 Git LFS 管理；`.gitattributes` 已把 `.pcd`、`.db`、`.bag`、
  图片与压缩包标记为二进制。
- 提交前检查 `git status`，确认没有误加 `*.bag`、`*.pcd`、`*.db3`、`node_modules/`
  `__pycache__/` 等产物。

---

## 6. 文档规范

- 面向使用者的说明进 `README.md` 或 `deploy/README.md`；跨仓库规约进 `docs/`；
  单仓库细节留在子仓库自己的 `README.md` / `docs/`。
- 改动行为、默认值、目录结构或命令时，**在同一次提交内更新对应文档**。
- 文档中的命令必须可直接复制执行；路径统一写相对路径或 `$ORION_ROOT`，不写个人机器绝对路径。
- 不提交实验报告、临时笔记、备份文件（`*.bak`、`*.orig`）与截图草稿。

---

## 7. 提交信息与 Git 钩子（必需）

`.githooks/` 是仓库规范组件，**不得删除或绕过**。克隆后一次性启用：

```bash
git config core.hooksPath .githooks
git config commit.template .gitmessage
chmod +x .githooks/*
```

提交信息格式为 `<type>(<scope>): <subject>`：

- `type` ∈ `feat fix perf docs style refactor test build ci chore revert merge`
- `scope` 为主仓库白名单 `repo` `docs` `hooks` `ci` `deps` `workspace` `nav-ws` `web` `deploy`，可省略
- `subject` 为中文简述、显示宽度 ≤ 72、结尾不加句号
- 标题与正文之间空一行，正文每行显示宽度 ≤ 100
- 多类改动用 `; ` 连接，每段单独校验；破坏性改动在 type/scope 后加 `!` 并在正文说明迁移方式

分支名须为 `main` / `develop` / `release/<版本>` / `<type>/<描述>`。规则参数集中在
`.githooks/lib.sh`，修改后执行 `bash -n .githooks/*` 并至少试跑一条合规、一条不合规的提交信息。

`pre-commit` 会拦截 `build/` `dist/` `node_modules/` `.nuxt/` `.output/` `__pycache__/` 等产物路径、
超过 5 MB 的单个文件、未解决的冲突标记与无 `.gitmodules` 的 gitlink。主仓库的钩子只做边界检查，
代码风格与测试仍需按第 8 节在对应子仓库执行。

---

## 8. 提交前检查

按改动范围选择，**至少跑完对应子仓库的检查**：

| 改动 | 必跑 |
| --- | --- |
| `deploy/`、`.githooks/`、`docs/` | `just --justfile deploy/justfile check`（含 `bash -n`、单元渲染、`systemd-analyze verify`）；安装后再对 `/etc/systemd/system/nav-web@*.service`、`orion-web@*.service` 跑一次 `systemd-analyze verify` |
| `nav-ws/` C++ | `just build`；`just test`；涉及风格时 `just test-lint` |
| `nav-ws/` 上位机后端（`src/nav_web`，已退出 colcon） | `just native-build`；`just native-test`（或 `ctest --test-dir build-native -R 'test_(ipc_adapter\|routes\|mission\|map_store)'`） |
| `web/` 前端 | `djust web-build`；`npm run test`；`npm run typecheck`；SDK 改动加 `npm run check --workspace hik-ptu-web-sdk` |

补充要求：

- 单元文件改动后用 `systemd-analyze verify` 检查语法，并确认 `%i` 占位与 `After=`/`Requires=` 依赖正确。
- 部署脚本改动后，先用 `just --justfile deploy/justfile install-systemd-check` 渲染单元并校验
  `@ORION_ROOT@` / `@NAV_WS_DIR@` 替换结果，再在可回退的环境执行
  `sudo ./deploy/install-systemd.sh <user>` 验证，最后恢复原单元。
- 钩子、脚本或安装逻辑改动不得只靠 `--no-verify` 提交；推送前必须用正常流程复验。

---

## 9. 部署变更与兼容

- 单元拆分/改名（如 `nav-web.service` → `nav-web@.service`，并拆分出负责页面的
  `orion-web@.service`）属于破坏性变更：README 必须给出 `systemctl disable --now`、
  删除旧单元、重新安装的迁移步骤。
- 旧的 `/etc/systemd/system/` 单元与 `nav-ws/scripts/` 下的部署脚本（`run_nav_web.sh`、
  `run_prior_map.sh`、`systemd/`）已移除，新改动只落在 `deploy/`；`nav-ws/scripts/fuse_maps.py`
  是离线地图工具，不属于部署层。
- 任何影响真机安全的改动（急停 `/estop`、SDK 控制权 `/astrall/enable`、底盘桥接）必须在
  `deploy/README.md` 或 `nav-ws/README.md` 中写明操作顺序与回退方式。
