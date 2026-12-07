# ORION

**Omni-Robot Interactive Online Navigation**

ORION 是一个面向全向机器人（Omni-Robot）的交互式在线导航系统，提供实时建图、在线路径规划、人机交互控制与仿真验证能力。系统采用 Web 控制台 + 机器人端在线导航内核的架构，支持在真实机器人与仿真环境之间切换，并可自托管 Lichtblick 在浏览器查看 ROS 2 实时数据。

> 状态：开发中

## 仓库结构与开发

| 路径 | 说明 |
| --- | --- |
| `nav-ws/` | 机器人端 ROS 2 导航内核，submodule（仓库 `nav-ws`） |
| `web/` | Web 控制台（导航 + 云台，单一 Nuxt 应用），submodule（仓库 `web-console`） |
| `deploy/` | 部署层：systemd 单元、独立 Lichtblick 自托管容器及其布局、运行包装脚本、装机文档 |
| `docs/` | 主仓库文档 |
| `CONTRIBUTING.md` | 开发与贡献规范（工程边界、检查项、部署口径） |

克隆时拉取子仓库：

```bash
git clone --recurse-submodules git@github.com:xiaozhuABCD1234/ORION.git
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
`nav-ws/` 或 `web/` 仓库提交。

---
