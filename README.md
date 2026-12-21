# ORION

**Omni-Robot Interactive Online Navigation**

sentry 分支使用 ROS 2 导航与 RViz 交互，支持实时建图、路径规划和 Gazebo 仿真。在 `nav-ws` 下执行 `just build` 和 `just sim`，即可启动 RMUL 2027 赛场、全向哨兵及双 MID-360。

局部规划默认使用 DWA。在 `nav-ws` 下运行 `just sim local_controller:=mppi` 可试用[全向 MPPI](nav-ws/src/mppi_local_planner/README.md)。

> 状态：开发中

## 仓库结构与开发

| 路径 | 说明 |
| --- | --- |
| `nav-ws/` | 机器人端 ROS 2 导航内核，submodule（仓库 `nav-ws`） |
| `deploy/` | [哨兵部署](deploy/README.md)、systemd 导航单元和依赖检查 |
| `CONTRIBUTING.md` | 开发与贡献规范（工程边界、检查项、部署口径） |

克隆时拉取子仓库：

```bash
git clone --branch sentry --recurse-submodules git@github.com:xiaozhuABCD1234/ORION.git
# 已克隆过的仓库：
git submodule update --init --recursive
```

首次克隆后启用 Git 钩子（分支名、提交信息、文件大小等校验）：

```bash
git config core.hooksPath .githooks
chmod +x .githooks/*
```

开发流程、代码归属与提交前检查见 [CONTRIBUTING.md](CONTRIBUTING.md)；提交信息模板见
[.gitmessage](.gitmessage)，钩子规则见 CONTRIBUTING.md。业务代码请进入
`nav-ws/` 仓库提交。

---
