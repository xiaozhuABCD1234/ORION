# 客户端（clients/）

`clients/` 是**上位机消费者**，不属于 Bazel 图，也不进入核心发布包。

| 目录 | 技术栈 | 状态 |
| --- | --- | --- |
| `web/` | Nuxt 4 + Nitro | demo |
| `android/` | Android | 预留 |
| `ios/` | iOS | 预留 |

## 契约

客户端只依赖 `nav_web` 的 REST/WebSocket：

| 接口 | 说明 |
| --- | --- |
| `GET /api/health` | 存活、状态、版本、uptime |
| `GET /api/version` | 名称与版本 |
| `/api/**` | 导航、地图、任务等业务接口 |
| `/ws/state` | 状态快照 + 增量字段 |

- 默认后端：`http://127.0.0.1:18091`（仅回环）。
- demo 客户端通过 Nitro 同源代理 `/nav-api/**`、`/nav-ws/state`，对外 `18090`。
- 契约变更必须同时更新 `ros/src/nav_web` 的路由测试与本文档。

## 约束

1. 客户端不读 ROS 源码、不链接 C++、不复制核心算法。
2. 客户端各自构建（npm / Gradle / Xcode），失败不阻塞核心 CI。
3. 机器人发布包默认不含客户端；需要演示时显式打包：

```bash
./remote/package_orion.sh --artifact rk3588 --client web
```

4. 架构不变量：`rm -rf clients/` 后，核心仍能构建、测试、部署。
