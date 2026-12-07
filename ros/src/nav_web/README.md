# nav_web

**导航后端 API 服务**：C++17 + rclcpp，HTTP/WebSocket 由 **Boost.Beast** 提供，地图分块与预览
PNG 由 **libpng** 编码，JSON 用 **nlohmann_json**，地图 YAML 解析用 **yaml-cpp**，
地图下载的 ZIP 打包用 **libzip**（deflate 压缩，偏移超过 4 GiB 自动转 ZIP64）。

它只提供 ROS 桥接与导航 REST/WebSocket，**不托管任何前端产物**，也不再拉起相机/云台控制台。
默认只监听内部地址 `127.0.0.1:18091`，由 `ORION/web` 的唯一 Nuxt 应用（`18090`，Nitro）反向
代理访问：

| 前端路径 | 代理到 |
| --- | --- |
| `/nav-api/**` | `http://127.0.0.1:18091/api/**` |
| `/nav-ws/state` | `ws://127.0.0.1:18091/ws/state` |

浏览器只访问 `http://<host>:18090`；`18091` 不需要也不应该对外暴露。

## 代码结构

| 文件 | 职责 |
| --- | --- |
| `src/main.cpp` | 命令行参数、节点/服务/任务/录包装配、信号与退出顺序 |
| `src/ros2_adapter.cpp` | 栅格/路径/急停/底盘订阅，目标/轨迹/遥控发布，TF 位姿，模式与建图操作 |
| `src/http_server.cpp` | Boost.Beast HTTP/1.1 + WebSocket（`/ws/state`，5Hz 差量推送） |
| `src/routes.cpp` | REST 契约与 JSON 404；非 `/api` 路径交由 HTTP 层处理 |
| `src/map_store.cpp` | 不可变栅格快照、多分辨率分块、内容寻址 key、manifest 缓存 |
| `src/png.cpp` | 占据图 → 8 位调色板 PNG（与前端配色一致） |
| `src/storage.cpp` | 已保存地图的 yaml/pgm/zip 读写、预览、重命名、删除 |
| `src/mission.cpp` | 航点任务状态机（IDLE/READY/NAVIGATING/DWELLING/PAUSED/DONE） |
| `src/recorder.cpp` | `ros2 bag record` 子进程与磁盘余量 |

## 构建与运行

```bash
just --justfile deploy/justfile build --packages-select nav_web
ros2 launch nav_web nav_web.launch.py
```

`launch/nav_web.launch.py` 默认 `host=127.0.0.1`、`port=18091`，`--host/--port` 仍可覆盖：

```bash
ros2 launch nav_web nav_web.launch.py host:=127.0.0.1 port:=18091
ros2 run nav_web nav_web --host 127.0.0.1 --port 18091
```

前端开发与部署见 `ORION/web`（Nuxt 单应用）以及部署层 `deploy/README.md`；前端构建不再属于
本包。

## 测试

```bash
colcon test --packages-select nav_web
colcon test-result --verbose
```

gtest 覆盖 PNG 渲染、分块金字塔与内容寻址、地图存储（PGM/YAML/ZIP/名称校验含 YAML
非法输入分类）、HTTP 响应序列化（HEAD/204/304/keep-alive/头部注入）、query 解码边界、
航点任务状态机；不依赖真实机器人或相机。

## 接口

- `GET /api/config`（`state_hz`、`map_transport`）、`GET /api/state`、`WS /ws/state`
- 地图：`/api/map/manifest`、`/api/map/tiles/{level}/{x}/{y}/{digest}.png`（ETag + 长期缓存）、`/api/map.png`
- 地图管理：`/api/maps`、`/api/maps/preview|download`、`/api/maps/rename|delete`、`/api/map/save|clear`
- 导航：`/api/goal`、`/api/cancel`、`/api/estop`、`/api/chassis`、`/api/teleop`、`/api/mode`
- 任务：`/api/mission`、`/api/mission/load`、`/api/mission/{start,pause,resume,skip,cancel}`
- 录包：`/api/record/{start,stop}`

除 `/api/**` 与 `/ws/state` 外的路径一律返回 JSON `404`；`/ws/state` 由 HTTP 层直接升级为
WebSocket，不经过路由。

`/ws/state` 每秒最多推送 5 次：首帧完整，之后只发变化字段；每个连接只保留最新一帧。
导航模式下才允许下发目标与执行任务；前端依赖见 `ORION/web`。
