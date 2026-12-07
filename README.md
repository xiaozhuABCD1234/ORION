# ORION

**Omni-Robot Interactive Online Navigation**

ORION 是一个面向全向机器人的交互式在线导航系统：机器人端负责建图、定位、规划与控制，
`nav_web` 暴露 REST/WebSocket，浏览器、Android 等客户端只依赖这层契约。

> 状态：开发中

## 仓库结构

```text
ORION/
├── bazel/              # 构建规则、平台、工具链
├── third_party/        # ROS Jazzy / native / Node 桥
├── modules/            # 纯算法（无 ROS）+ ros2_launcher
├── ros/src/            # ROS 2 包：节点、接口、插件、nav_web
├── platform/           # 板级适配
├── clients/            # 上位机（可替换；web 为 demo）
├── remote/             # 构建、打包、部署、OTA
├── config/             # 运行配置与可视化布局
├── docker/             # 开发、CI、aarch64 sysroot
├── docs/               # 架构与重构文档
└── justfile            # 开发入口
```

依赖方向：`third_party → modules → ros/src ← platform`，`ros/src` 与
`clients/*` 只通过 `nav_web` 的 REST/WS 契约相连；`remote/` 消费构建产物。

## 快速开始

```bash
git clone --recurse-submodules git@github.com:xiaozhuABCD1234/ORION.git
cd ORION
git config core.hooksPath .githooks
chmod +x .githooks/*

just build          # colcon，源码在 ros/src
just test
just build-bazel    # Bazel，默认 x86_64
just test-bazel
```

Bazel 版本固定在 [.bazelversion](.bazelversion)（8.4.1）。`tools/bazel` 会优先使用
bazelisk，其次使用本机的 `bazel-8.4.1`。

## 客户端

`clients/` 不属于 Bazel 图。当前只有 `clients/web`（Nuxt demo，独立仓库）；
后续 Android/iOS 客户端直接加目录，各自构建，不进入机器人发布包。
契约见 [clients/README.md](clients/README.md)。

## 文档

- [重构方案](docs/bazel-refactor-plan.md)
- [重构进度](docs/bazel-refactor-progress.md)
- [贡献规范](CONTRIBUTING.md)
- [ROS 2 工作区说明](ros/README.md)
- [部署说明](remote/README.md)
