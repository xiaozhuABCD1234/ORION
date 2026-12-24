# 璇玑导航 Web API

适用分支：`Astrall`（璇玑真机）。本文档整理导航后端 `nav_web` 与控制台 Nitro 层对外的 HTTP/WebSocket 契约，
覆盖原生 IPC 与 ROS 2 两种后端。REST 的 OpenAPI 3.1 描述见 [openapi.yaml](openapi.yaml)。

实现位置：

- REST / WebSocket：`nav-ws/src/nav_web/`（`src/routes.cpp`、`src/http_server.cpp`、`ros2/src/routes.cpp`）
- 控制台同源反代与扩展：`web/console/server/routes/nav-api/**`、`web/console/server/routes/nav-ws/state.ts`
- 原生/ROS 2 启动方式：`deploy/README.md`、`nav-ws/src/nav_web/ros2/README.md`

> 本文覆盖导航与一键回充接口。控制台自身的相机、云台、设备管理接口（`/api/ptu/**`、`/api/config` 等）不在本文范围内。

## 1. 访问地址

璇玑部署中 `nav_web` 有两种后端，由 `NAV_WEB_BACKEND` 选择：

| 后端 | 进程/入口 | 说明 |
| --- | --- | --- |
| `astrall_ros2` | `build/nav_web_ros2/nav_web`，连接 ROS 2 导航栈 | 璇玑推荐配置；只监听 Unix 域套接字 `ORION_WEB_SOCKET`，不开启 TCP 端口 |
| `native`（默认） | `build-native/nav_web/nav_web`，通过 IPC 连接 `orion_nav` | 默认只监听 `127.0.0.1:18091` |

对外统一通过 Web 控制台（Nitro，默认 `0.0.0.0:18090`）访问：

| 入口 | REST 基址 | WebSocket | 说明 |
| --- | --- | --- | --- |
| 控制台同源（推荐） | `http://<robot-host>:18090/nav-api` | `ws://<robot-host>:18090/nav-ws/state` | 页面地址为 `http://<robot-host>:18090/` |
| nav_web 原生直连 | `http://127.0.0.1:18091/api` | `ws://127.0.0.1:18091/ws/state` | 仅在 `native` 后端且本机可访问 |
| nav_web ROS 2 后端 | Unix socket `ORION_WEB_SOCKET` | 同左 | 无 TCP/TLS，仅 Nitro 通过 socket 连接 |

控制台 Nitro 的转发规则：

- `/nav-api/<rest>` → nav_web `/api/<rest>`，保留方法、请求体、查询串、状态码、响应头和二进制响应。
- `/nav-ws/state` → nav_web `/ws/state`，双向转发 WebSocket 文本帧（业务上只由服务端推送）。
- 例外：`/nav-api/relocalization/maps`、`/nav-api/relocalization/select`、`/nav-api/stack/restart`
  由 Nitro 自己的路由处理，不会转发给 nav_web。

后文 REST 路径均相对于 `BASE = http://<robot-host>:18090/nav-api`。直连 nav_web 时在路径前加 `api`
（即 `/state` 对应 `http://127.0.0.1:18091/api/state`）。

```bash
export BASE=http://192.168.1.100:18090/nav-api
```

### 1.1 后端能力差异

| 能力 | `native` | `astrall_ros2` |
| --- | --- | --- |
| 全部通用 REST/WS（状态、地图、导航、任务、录包） | 支持 | 支持 |
| `charging` 状态字段与 `/charging/*` 接口 | — | 支持 |
| `/map/activate` | 支持 | — |
| 直连 nav_web 的 `/relocalization/maps`、`/relocalization/select` | 支持 | — |
| `/nav-api/relocalization/maps`、`/nav-api/relocalization/select`（控制台扩展） | 支持 | 支持 |
| `/nav-api/stack/restart`（控制台扩展） | 支持 | 支持 |
| `/map/save` 额外保存点云 | 取决于 `relocalization` 是否为 native 且 `can_save_pcd` | 只保存 2D yaml/pgm |
| 录包实现 | `orion_nav` 内 MCAP | `ros2 bag record` 子进程 |

### 1.2 鉴权、跨域与网络边界

- **没有内置登录、Token 或权限校验**。控制台默认监听 `0.0.0.0:18090`，只适用于可信局域网。
- **不返回 CORS 头**，页面和接口按同源方式设计。跨域调用、脚本调用应走服务端代理或同源部署。
- 仅 `/nav-api/relocalization/select` 和 `/nav-api/stack/restart` 校验 `Origin`：请求头 `Origin` 必须
  与目标 URL 的 origin 完全一致，否则返回 `403`。浏览器同源页面会自动满足；命令行调用需要自行带上
  `-H "Origin: http://<robot-host>:18090"`。
- 不要将 `18091` 或 Unix socket 暴露到机器人外部；如果必须开放到非可信网络，请在反向代理层增加 TLS 与认证。
- 请求体上限 1 MiB，请求头上限 64 KiB；JSON 请求体必须是对象。
- 部分接口会重启导航服务、使能/关闭底盘输出或让机器人运动；调用方应自行确认现场安全。

### 1.3 通用约定

- 写操作使用 `POST` 和 `Content-Type: application/json`；空请求体通常按 `{}` 处理。
- 成功响应一般为 HTTP 200。读接口直接返回数据对象；写接口通常返回 `{"ok": true, ...}`。
- 失败响应有两种形态，调用方应按 `error ?? message` 读取原因：
  - 参数/路由/状态异常：`{"ok": false, "error": "..."}`
  - 业务操作失败：`{"ok": false, "message": "..."}`
- 常见状态码：`400` 查询串或 JSON 无效；`404` 路径不存在、地图/分块不存在；`405` 方法不允许（仅部分路由显式校验）；
  `409` 模式/任务/急停/充电等状态冲突或业务失败；`422` 字段类型或取值无效；`500` 内部错误；
  `503` 在线地图清空失败等服务不可用情况。
- 经控制台反代时，后端不可达返回 `502` 与 `{"ok": false, "error": "nav_web 后端不可达"}`；
  WebSocket 以关闭码 `1011` 结束。
- 地图和任务等操作返回的 `ts`/`last_ts` 为 Unix 秒（浮点）；`stamp_sec` 为 ROS 时间戳秒。

## 2. 快速开始

```bash
# 1) 查看当前模式、定位和任务状态
curl -s "$BASE/state" | jq '{mode, robot, mission: .mission.state}'

# 2) 切到导航模式（需满足 navigation_available，失败返回 409 及原因）
curl -s -X POST "$BASE/mode" -H 'Content-Type: application/json' -d '{"mode":"navigation"}'

# 3) 确认可导航并下发单点目标（米、米、弧度）
curl -s "$BASE/state" | jq '.mode'
curl -s -X POST "$BASE/goal" -H 'Content-Type: application/json' -d '{"x":1.5,"y":-0.8,"yaw":0}'

# 4) 取消当前目标 / 急停
curl -s -X POST "$BASE/cancel"
curl -s -X POST "$BASE/estop" -H 'Content-Type: application/json' -d '{"on":true}'
curl -s -X POST "$BASE/estop" -H 'Content-Type: application/json' -d '{"on":false}'
```

WebSocket 最小示例（浏览器）：

```js
const ws = new WebSocket(`${location.protocol === "https:" ? "wss" : "ws"}://${location.host}/nav-ws/state`)
let snapshot = null
ws.onmessage = (event) => {
  const frame = JSON.parse(event.data)
  if (frame.type !== "state") return
  // 首帧为完整快照；之后是变化字段（顶层 key 粒度）
  snapshot = snapshot === null ? frame.data : { ...snapshot, ...frame.data }
}
```

## 3. 状态与行为树

| 方法与路径 | 说明 |
| --- | --- |
| `GET /config` | 返回 `{"state_hz": 5, "map_transport": "tiles"}` |
| `GET /state` | 返回完整 `Snapshot`（见[数据模型](#13-数据模型)），可用于首屏加载或断线后重同步 |
| `WS /nav-ws/state` | 实时状态推送，详见[第 12 节](#12-websocket-状态流) |
| `GET /bt/tree` | 当前行为树结构：`{tree, nodes:[{id,parent,name,kind}]}`，`parent=-1` 表示根 |
| `GET /bt/status` | 行为树当前节点状态、任务状态、重试次数和最近 200 条转换日志（`log`） |
| `GET /local_costmap` | 按需返回局部代价图：`{ready:false}` 或带 `data` 栅格数组的元数据 |

`/bt/status` 形如：

```json
{
  "tree": "Patrol",
  "nodes": {"5": {"state": "RUNNING", "elapsed": 1.23}},
  "state": "NAVIGATING",
  "index": 0,
  "retries": 0,
  "reason": "",
  "revision": 12,
  "log": [{"seq": 12, "time": 1766563200, "text": "目标已完成", "index": 0}]
}
```

`GET /state` 中的 `bt` 字段与 `/bt/status` 相同，但不包含 `log`。`/local_costmap` 的 `data` 为
行主序 `int8` 数组（`-1` 未知、`0` 空闲、`1..100` 占据），只在请求本接口时返回；`/state` 中的
`local_costmap` 只包含元数据。

## 4. 地图

| 方法与路径 | 请求/查询 | 响应 |
| --- | --- | --- |
| `GET /map/manifest` | — | 实时栅格元数据 + `tile_size` + 多级 `levels` 分块清单 |
| `GET /map.png` | — | 完整地图 PNG；带 `ETag`（版本号）与 `Cache-Control: no-cache` |
| `GET /map/tiles/{level}/{x}/{y}/{digest}.png` | — | 地图分块 PNG，`ETag` 为摘要，`Cache-Control: public, max-age=31536000, immutable` |
| `GET /maps` | — | `{"ok": true, "maps": [SavedMap...]}`，按修改时间倒序 |
| `GET /maps/preview` | `name`（必需）、`crop`（存在即裁剪） | 已保存地图的预览 PNG |
| `GET /maps/download` | `name`（必需） | 地图 ZIP（yaml + pgm，存在同名 pcd 时一并打包） |
| `POST /maps/rename` | `{"name": "旧名", "new_name": "新名"}` | `{"ok": true, "name": "新名"}` |
| `POST /maps/delete` | `{"name": "地图名"}` | `{"ok": true, "name": "地图名"}` |
| `POST /map/save` | `{"name": "可选"}` | `{"ok": true, "name": "...", "message": "<保存路径前缀>"}` |
| `POST /map/clear` | `{}` | `{"ok": true, ...}`；仅建图模式可用 |
| `POST /map/activate` | `{"name": "地图名"}` | 加载同名 pcd 并触发重定位；**仅 native 后端** |

要点：

- 地图名规则：去除首尾空白后 1–64 个字符，只允许 ASCII 字母数字、空格、`_`、`-` 与 CJK 统一表意文字
  （`U+4E00–U+9FFF`）；非法名称返回 400。
- 分块清单的每项为 `{x, y, width, height, key, empty}`。`x/y` 是整图中的**像素偏移**，`key` 才是
  拼 URL 用的值（格式 `<level>/<tile_x>/<tile_y>/<digest>`，后两段是 512 单元格分块索引）。
  例如 `key = "0/0/1/3f2a..."` 对应 `GET /map/tiles/0/0/1/3f2a....png`。`empty` 为 true 的分块可跳过请求。
- 分块请求失败（清单已更新或 key 过期）返回 404 `{"ok": false, "error": "地图分块已更新，请刷新分块清单"}`。
- `map.png` 与分块均支持 `If-None-Match`，命中时返回 304 且无响应体。`map.png` 尚无地图时返回 404。
- `map/manifest` 的 `levels` 从 `level: 0`（原始分辨率，`scale: 1`）开始逐级 2× 降采样，`scale` 为 2 的幂；
  `tile_size` 固定 512，分块尺寸在边缘可能更小。
- 已保存地图位于 `NAV_WEB_MAPS`（默认 `nav-ws/PCD/web`）。`/maps` 的 `paired` 表示同名 `.pcd` 是否存在；
  重命名/删除会同步处理同名 `.pcd`，ROS 2 后端还会同步处理 `.pcd.dock.json`。
- `/map/save` 将当前在线栅格保存为 `<name>.yaml` + `<name>.pgm`；不传 `name` 时自动生成 `occ_YYYYMMDD_HHMMSS`。
  同名已存在或地图未就绪返回 409 业务失败。native 后端在支持点云保存时还会写入 `<name>.pcd`。
- `/map/activate` 仅 native 后端提供，要求当前无导航任务且同名 `.yaml` 与 `.pcd` 均存在；
  ROS 2 部署请使用第 10 节的 `/relocalization/select` 并重启导航栈。
- ROS 2 后端没有 `/map/activate` 路由；`/map/clear` 只能在 `mode.current = "mapping"` 时调用，失败返回 503。

更多字段见[数据模型](#13-数据模型)中的 `MapMeta`、`MapManifest`、`SavedMap`。

## 5. 导航控制

| 方法与路径 | 请求体 | 响应 |
| --- | --- | --- |
| `POST /mode` | `{"mode": "mapping" \| "navigation"}` | `{"ok": true, "mode": ModeState}` |
| `POST /goal` | `{"x": number, "y": number, "yaw": number}`（`yaw` 可省，默认 0） | `{"ok": true}` |
| `POST /cancel` | `{}` | `{"ok": true}` |
| `POST /estop` | `{"on": boolean}`（省略按 `true`） | `{"ok": true, "estop": boolean}` |
| `POST /chassis` | `{"on": boolean}`（省略按 `true`） | `{"ok": true/false, "message": "..."}` |
| `POST /teleop` | `{"enabled": boolean, "linear": number, "angular": number}` | `{"ok": true, "teleop": TeleopState}` |

要点：

- **模式切换**：`POST /mode` 切到 `navigation` 前检查 `mode.navigation_available`（planner、robot_control、
  全局地图/ESDF/轮廓、局部规划状态、急停、底盘使能等），不满足时返回 409，原因在 `error`。
  请求值与当前值相同时直接返回当前 `ModeState`，不会取消任务；真正切换时会取消任务并关闭遥控。
  请求 `mode` 不是 `mapping`/`navigation` 返回 422。
- **单点目标**：仅当 `mode.current = "navigation"`、`mode.navigation_available = true` 且未急停时接受，
  否则返回 409。`x/y/yaw` 必须为有限数字；目标坐标系为 `frames.world`（通常 `map`）。
  新目标会替换当前任务，生成 `mission.single = true` 的单点任务。native 后端还会额外检查目标是否落在
  当前地图范围内，超出时返回 409 `目标超出地图范围`。
- **取消**：`POST /cancel` 取消当前任务/目标并回到空闲（任务 `state = "IDLE"`），不需要导航模式。
  ROS 2 后端在回充锁定期间会返回 409。
- **急停**：`POST /estop` 的 `on=true` 会暂停任务、关闭遥控并发布急停；`on=false` 仅解除锁定。
  急停期间 `mode.navigation_available` 为 false 且 `mode.missing` 含 `"急停已触发"`；
  `POST /goal`、任务 `start/resume/skip` 和使能遥控会被拒绝。
  这是软件急停，**不能替代硬件急停**，也不保证中止充电/离桩等 SDK 自主动作（见第 9 节）。
- **底盘使能**：`POST /chassis` 打开/关闭底盘速度输出。相关服务不可用时返回 HTTP 409 与 `{ok:false,message}`。
  当底盘命令仲裁节点存在时，底盘未使能会阻止导航就绪。
- **遥控**：`linear` 为前进速度（m/s），`angular` 为绕 z 轴角速度（rad/s），**没有横向速度字段**。
  值会被限制在启动参数范围内（默认 `--teleop-linear 0.6`、`--teleop-angular 1.2`）。
  使能遥控会暂停任务并取消导航目标；使能后必须至少每 0.6 秒重复发送一次心跳请求，超时自动停车。
  急停期间使能遥控返回 409；`enabled=false` 立即发布零速度。
- 回充锁定期间（ROS 2 后端），除 `/estop`、`/charging/**` 外的 POST 会返回 409
  `"回充期间禁止切换任务或底盘控制"`；`/record/**` 例外。

## 6. 任务与云台联动

| 方法与路径 | 请求体 | 响应 |
| --- | --- | --- |
| `GET /mission` | — | 当前 `MissionSnapshot` |
| `POST /mission/load` | `{"waypoints": [WaypointInput...], "loop": boolean}` | `{"ok": true, "mission": MissionSnapshot}` |
| `POST /mission/start` | `{}` | `{"ok": true, "mission": MissionSnapshot}` |
| `POST /mission/pause` | `{}` | `{"ok": true, "mission": MissionSnapshot}` |
| `POST /mission/resume` | `{}` | `{"ok": true, "mission": MissionSnapshot}` |
| `POST /mission/skip` | `{}` | `{"ok": true, "mission": MissionSnapshot}` |
| `POST /mission/cancel` | `{}` | `{"ok": true, "mission": MissionSnapshot}` |
| `POST /mission/ptu` | 见下方协议 | `{"action": ...}` |

`waypoints` 最多 1000 项；不传或为空数组会清空任务并回到 `IDLE`。每项：

- `x`, `y`（必需，有限数字）；`yaw`（默认 0，rad）；`dwell`（默认 0，范围 0–86400 s）；`name`（字符串）。
- `ptu`（可选）：`{"driver": "hikvision" | "gimbal", "presetId": 1..2147483647, "presetName": "...",
  "timeout": 1..300, "pan": -360..360, "tilt": -90..90}`。`presetId` 必须为整数，`timeout` 默认 15；
  `pan` 和 `tilt` 要么同时给出，要么都不给。
- 参数非法时返回 422（云台字段错误可能为 `"云台配置无效"`/`"标定角度无效"`）；加载成功会取消当前任务，
  空任务为 `IDLE`，否则为 `READY`。

`start` 会从头开始巡检；`start/resume/skip` 要求 `mode.current = "navigation"`、
`navigation_available = true` 且未急停，否则 409；`pause`/`cancel` 不受此限制。
`loop=true` 时完成最后一站后回到第一站继续，否则 `DONE`。失败状态可用 `resume` 重试、`skip` 跳过或 `cancel` 结束。

### 6.1 任务状态

| 状态 | 含义 |
| --- | --- |
| `IDLE` | 无任务/已取消 |
| `READY` | 已加载航点，等待 `start` |
| `NAVIGATING` | 正在前往当前航点 |
| `RECOVERING` | 局部规划脱困或失败后的恢复等待 |
| `PTU_MOVING` | 已到达，等待云台预置位完成 |
| `DWELLING` | 到达后在航点停留计时 |
| `PAUSED` | 已暂停（人工暂停或急停触发） |
| `FAILED_PAUSED` | 失败后暂停，需 `resume`/`skip`/`cancel` |
| `DONE` | 任务完成（`loop=false`） |

`MissionSnapshot` 的 `failure` 为最近失败原因，`warnings` 保留最多 100 条云台告警，
`remaining` 为到当前航点的直线距离（无当前航点时为 `null`），`dwell_remaining` 为剩余停留秒数。

### 6.2 云台（PTU）协同协议

带 `ptu` 的航点到达后，行为树进入 `PTU_MOVING` 并通过 `/mission/ptu` 等待外部执行预置位。
控制台服务端的 `mission-ptu` 插件默认承担执行方；保持控制台服务运行即可，浏览器关闭不影响任务。
超时（航点 `timeout`，默认 15 s）、设备不匹配或控制台离线会产生告警并继续原定 `dwell`。

若要用自己的程序接管云台动作，需实现以下轮询协议（同一时刻仅一个 `owner` 可领取动作）：

1. 轮询：`POST /mission/ptu`，body `{"owner": "<实例标识>"}`。有待执行动作时返回
   `{"action": {"id": "...", "ptu": {...}, "remaining": 秒数}}`；否则返回 `{"action": null}`。
2. 执行期间保活：周期性发送 `{"owner": "<同一 owner>", "id": "<action.id>"}`。返回 `null` 表示动作已被取消/超时/急停。
3. 完成：发送 `{"owner": "...", "id": "<action.id>", "finished": true, "error": "失败原因或空串"}`；
   被接受时响应 `{"action": true}`，否则 `{"action": null}`。`error` 最多 1024 字节，超过返回 422。

首次请求携带 `finished=false` 且 `id` 为空时绑定 `owner`；之后 `owner` 或 `id` 不匹配、已超时、
任务已不处于 `PTU_MOVING`、发生急停时都返回 `action: null`。

## 7. 重定位与导航栈

| 方法与路径 | 请求体 | 响应 | 可用性 |
| --- | --- | --- | --- |
| `POST /relocalization/trigger` | `{}` | `{"ok": true/false, "message": "..."}` | native + ROS 2 |
| `GET /relocalization/maps` | — | 控制台：`{"ok": true, "dir": "...", "maps": [PcdMap...]}` | 控制台扩展（全部后端）；直连 nav_web 仅 native |
| `POST /relocalization/select` | `{"name": "地图.pcd"}` | 控制台：`{"ok": true, "name": "...", "map_path": "...", "message": "..."}` | 控制台扩展（全部后端）；直连 nav_web 仅 native |
| `POST /stack/restart` | `{}` | `{"ok": true, "message": "..."}` | 仅控制台 |

要点：

- `POST /relocalization/trigger` 触发一次重定位（对应导航栈的重定位服务）。服务不可用、超时或触发失败时
  返回 409（形态 `{ok:false,message}`）。结果会反映在 `state.relocalization` 的 `attempted/last_ok/message/last_ts`。
- 控制台路径 `/nav-api/relocalization/maps` 读取 `NAV_PCD_DIR`（默认 `nav-ws/PCD`）下的 `.pcd` 文件，
  `modified` 为 ISO 8601 UTC 字符串（`toISOString()`），与 nav_web 直连的本地时间格式不同。
- 控制台路径 `/nav-api/relocalization/select` 会：校验 `Origin` → 将后端切到 mapping 以停止导航控制
  （仅设置 `ORION_WEB_SOCKET` 时）→ 将所选 PCD 的绝对路径写入重定位参数文件 → 同步先验 2D 地图路径 →
  `sudo -n systemctl restart nav-stack@<user>` → 等待并重启 nav-web。
  因此它可能耗时数秒并中断当前任务；返回 403/400/404/409/500 均表示未完成切换。
- 控制台路径 `/nav-api/stack/restart` 也会先要求 `Origin` 匹配，向导航后端确认 `mode=mapping` 与关闭遥操作后
  重启 `nav-stack@<user>`；若后端未确认停止则不重启（502），`systemctl` 失败返回 503。
- 这两个控制台扩展接口依赖部署脚本安装的免密 sudoers 规则（`install-systemd.sh`），并只适合由本地页面操作。
- 直连 nav_web（仅 native）时，`GET /relocalization/maps` 返回 `{"ok":true,"maps":[...]}`（无 `dir`，`modified`
  为 `YYYY-MM-DD HH:MM:SS` 本地时间），`POST /relocalization/select` 仅加载所选点云，不重启服务。

## 8. 录包

| 方法与路径 | 说明 |
| --- | --- |
| `POST /record/start` | 开始录包，成功返回 `{"ok": true, "message": "<输出路径>"}` |
| `POST /record/stop` | 停止录包，成功返回 `{"ok": true, "message": "<输出路径>"}`；正常数秒，异常时等待收尾可达约 25–30 秒 |

- 状态在 `state.record`：`{"recording": bool, "bag": "<路径>", "disk_free_gb": number}`。
- 输出目录由 `--bags-dir`/`NAV_WEB_BAGS` 指定（默认 `nav-ws/bags`），实际目录在 `nav-web@` 服务工作目录下解析。
- ROS 2 后端启动 `ros2 bag record -s mcap --compression-mode file --compression-format zstd` 子进程，
  默认录制 `/livox/lidar`、`/livox/imu`、`/tf`、`/tf_static`、`/occupancy_map_2d/map`、`/costmap_2d/grid`、
  `/planner/path`、`/planner/web_command`、`/cmd_vel`。native 后端由 `orion_nav` 内 MCAP 录制器写入。
- 已在录制、正在停止或后端不可用时返回 409 `{"ok":false,"message":"..."}`；ROS 2 下回充锁定期间仍允许录包。

## 9. 一键回充（仅 ROS 2 后端）

`state.charging` 提供状态，`/charging/*` 提供动作。真机安全要求见
`nav-ws/src/nav_web/ros2/README.md`，操作前必须完成现场标定与验证。

```json
{
  "available": true,
  "locked": false,
  "label": "就绪",
  "map": "1234/56789/1766563200/0",
  "name": "arena",
  "point": {"id": "1234/56789/1766563200/0", "x": 1.2, "y": -0.4, "yaw": 0.0},
  "attempt": 0,
  "error": "",
  "sport": 46600,
  "fresh": true,
  "record": false,
  "return": true,
  "cancel": false,
  "undock": false,
  "confirm": false
}
```

| 方法与路径 | 请求体 | 说明 |
| --- | --- | --- |
| `POST /charging/record` | `{"map": "<state.charging.map>", "overwrite": bool}` | 将当前位姿标定为充电点，保存到地图同目录 `<pcd>.dock.json`；已有充电点时需 `overwrite=true` |
| `POST /charging/return` | `{"map": "<state.charging.map>"}` | 暂停/等待原任务空闲后导航到充电点并调用 SDK 上桩 |
| `POST /charging/cancel` | `{}` | 取消前往充电点的阶段（`state.charging.cancel` 为 true 时） |
| `POST /charging/undock` | `{}` | 在桩上且条件满足时下桩 |
| `POST /charging/confirm` | `{}` | 现场确认「待核实」状态（`state.charging.confirm` 为 true 时） |

要点：

- `charging.map` 是当前重定位实际加载 PCD 的文件身份（设备号/inode/mtime），不是人类可读地图名。
  调用 `record`/`return` 时必须原样携带状态中的 `map`；地图文件替换后需要重新标定。
- 每个动作是否允许以 `state.charging` 的布尔标志为准（`record/return/cancel/undock/confirm`），
  不允许时返回 409 `{"ok":false,"error":"当前状态不允许该充电操作"}`（其他原因同理）。
- `locked=true` 表示回充/下桩流程进行中；锁定时除 `/estop`、`/charging/**` 外的 POST 返回 409，
  `/record/**` 例外。
- 回充成功并恢复行走后，原巡检任务不会自动继续；`start/resume/skip` 会检查原地图、定位、
  行走模式和停车反馈，条件不满足返回 409，需要现场确认后按钮式恢复。
- **安全**：网页急停只能限制导航与普通速度控制，不能保证中止 SDK 自主动作；下桩/上桩期间需人员在现场，
  `EXITCHARGE` 仅用于离桩。超时、失联、急停或控制权异常会进入「待核实」并保持锁定，禁止重复发令。

## 10. 控制台扩展接口汇总

这些路径由 Nitro 额外处理。`/stack/restart` 只存在于控制台；`/relocalization/maps` 与 `/relocalization/select` 在 native 直连 nav_web 时也有同名路由，但语义见第 7 节。

| 方法与路径（相对于 `BASE`） | 说明 |
| --- | --- |
| `GET /relocalization/maps` | 列出可切换的 `.pcd` 先验地图（已在上文 7 节说明） |
| `POST /relocalization/select` | 切换先验地图并重启导航栈/后端（已在上文 7 节说明） |
| `POST /stack/restart` | 先确认停止导航控制，再重启 `nav-stack@<user>`（已在上文 7 节说明） |

除以上三个路径外，其余 `/nav-api/**` 都是对 nav_web `/api/**` 的透传。相机的 `/api/**`（非 `/nav-api`）
与 `/camera-proxy/**` 是控制台独立接口，见 `web/console/README.md`。

## 11. 消息字段：错误响应

```json
// 异常类错误
{"ok": false, "error": "请求参数无效"}

// 业务失败
{"ok": false, "message": "该地图名称已存在"}
```

HTTP 状态码与含义见 1.3。`ok=false` 时必有一个字符串字段 `error` 或 `message`；
不要只判断 HTTP 状态码而忽略 body 或反之。

## 12. WebSocket 状态流

| 入口 | URL |
| --- | --- |
| 控制台（推荐） | `ws://<robot-host>:18090/nav-ws/state` |
| nav_web 原生直连 | `ws://127.0.0.1:18091/ws/state` |

握手成功后，服务端以文本帧推送 JSON：

```json
{"type": "state", "data": { /* 完整 Snapshot，或变化的顶层字段 */ }}
```

- **首帧**是完整 `Snapshot`；此后的每一帧只包含相对上一帧发生变化的顶层 key（按值比较，非深度合并）。
  客户端收到后按顶层 key 浅合并到本地快照即可（`state = {...state, ...data}`）。
- 服务端约每 200 ms（5 Hz）采样一次。`ts` 每次都变，所以正常连接期间会持续收到至少包含 `ts` 的帧。
- 每个连接只保留最新一帧待发数据；慢客户端可能跳帧。协议没有序列号，若业务要求强一致，
  请定期调用 `GET /state` 或用重连后的首帧全量重建。
- 客户端发来的消息会被忽略；服务端不依赖客户端消息。
- 断线重连后重新等待首帧，并以首帧整体替换本地状态，避免残留旧字段。
- 仅 `/ws/state` 可以升级为 WebSocket；其他路径的升级请求返回 404 JSON。

完整 `Snapshot` 示例（`planning`、`charging` 等字段按后文数据模型与后端补充）：

```json
{
  "type": "state",
  "data": {
    "ts": 1766563200.123,
    "map": {
      "version": 3, "width": 1024, "height": 768, "resolution": 0.05,
      "origin_x": -12.8, "origin_y": -9.6, "frame_id": "map", "ready": true
    },
    "robot": {"x": 1.2, "y": -0.4, "yaw": 0.0},
    "goal": null,
    "path": [],
    "local_path": [],
    "local_costmap": {"ready": false},
    "robot_footprint": {"frame_id": "base_footprint", "points": [[0.3, 0.2], [-0.3, 0.2], [-0.3, -0.2], [0.3, -0.2]]},
    "planning": {"goal_active": false, "global": "ready", "local": "ready", "global_path_points": 0, "local_path_points": 0},
    "estop": false,
    "chassis": {"enabled": true},
    "relocalization": {"available": true, "attempted": false, "last_ok": false, "message": "", "last_ts": 0},
    "teleop": {"enabled": false, "linear": 0, "angular": 0, "published": 0, "last": [0, 0]},
    "mode": {"current": "navigation", "navigation_available": true, "missing": [], "reason": ""},
    "frames": {"world": "map", "robot": "base_footprint"},
    "mission": {
      "failure": "", "single": false, "warnings": [], "state": "IDLE", "index": 0,
      "loop": false, "dwell_remaining": 0, "remaining": null, "waypoints": []
    },
    "bt": {"tree": "Patrol", "nodes": {}, "state": "IDLE", "index": 0, "retries": 0, "reason": "", "revision": 0},
    "record": {"recording": false, "bag": "", "disk_free_gb": 12.3},
    "charging": {"available": true, "locked": false, "label": "就绪", "map": "", "name": "", "point": null,
                 "attempt": 0, "error": "", "sport": 0, "fresh": false, "record": false, "return": false,
                 "cancel": false, "undock": false, "confirm": false}
  }
}
```

## 13. 数据模型

### 13.1 Snapshot

| 字段 | 类型 | 说明 |
| --- | --- | --- |
| `ts` | number | 生成快照的 Unix 秒（浮点） |
| `map` | MapMeta | 实时栅格元数据 |
| `robot` | Pose \| null | `frames.world` 下的机器人位姿；定位/TF 不可用为 `null` |
| `goal` | Pose \| null | 当前目标；无目标为 `null` |
| `path` | number[2][] | 全局路径点，最多保留最后 2000 个 |
| `local_path` | number[2][] | 局部轨迹点，最多保留最后 400 个 |
| `local_costmap` | object | `{"ready": false}` 或局部代价图元数据；不含 `data` |
| `robot_footprint` | object | `{"frame_id": "...", "points": [[x, y], ...]}` |
| `planning` | object | `goal_active`、`global`、`local`、`global_path_points`、`local_path_points`；native 还含 `execution`、`recovering` |
| `estop` | boolean | 软件急停状态 |
| `chassis` | object | `{"enabled": boolean}` 底盘速度输出使能反馈 |
| `relocalization` | object | 重定位状态，见 13.6 |
| `teleop` | object | 遥控状态，见 13.5 |
| `mode` | object | 模式就绪状态，见 13.3 |
| `frames` | object | `{"world": "map", "robot": "<robot frame>"}` |
| `mission` | MissionSnapshot | 任务状态，见 13.7 |
| `bt` | object | 行为树当前状态（不含 `log`），见 13.9 |
| `record` | object | 录包状态，见 13.8 |
| `charging` | object | 仅 ROS 2 后端；见 13.10 |

### 13.2 MapMeta / Pose

`MapMeta`：

| 字段 | 类型 | 说明 |
| --- | --- | --- |
| `version` | integer | 地图版本号，每次栅格更新递增 |
| `width`, `height` | integer | 栅格列数、行数 |
| `resolution` | number | 每格米数 |
| `origin_x`, `origin_y` | number | 地图原点在世界系中的坐标（m） |
| `frame_id` | string | 地图坐标系（通常 `map`） |
| `ready` | boolean | 是否已收到地图 |

`Pose`：`{"x": number, "y": number, "yaw": number}`，单位 m / m / rad。路径点为 `[x, y]` 数组。

### 13.3 mode

| 字段 | 类型 | 说明 |
| --- | --- | --- |
| `current` | string | `"mapping"` 或 `"navigation"` |
| `navigation_available` | boolean | 当前是否允许导航 |
| `missing` | string[] | 未满足条件的列表（如节点未启动、地图未就绪、急停、底盘未使能） |
| `reason` | string | 拼接后的中文原因；可用时为空串 |

### 13.4 planning

`goal_active`（boolean）、`global`/`local`（后端规划状态字符串）、`global_path_points`/`local_path_points`（整数）。
native 后端额外提供 `execution` 与 `recovering`。这些状态字符串用于诊断，闭环判断请优先使用 `mode` 和 `mission.state`。

### 13.5 teleop

字段：`enabled`（boolean）、`linear`（m/s）、`angular`（rad/s）、`published`（已发送次数，整数）、
`last`（`[linear, angular]`，最近一次发布值）。

### 13.6 relocalization

公共字段：`available`（boolean，重定位服务可用）、`attempted`（boolean）、`last_ok`（boolean）、
`message`（string）、`last_ts`（number，Unix 秒）。native 后端还提供 `native`（boolean）、`map_path`（string）、
`can_save_pcd`（boolean）；ROS 2 后端不包含这三个字段。

### 13.7 MissionSnapshot

| 字段 | 类型 | 说明 |
| --- | --- | --- |
| `state` | string | 任务状态，见 6.1 |
| `single` | boolean | 是否为单点目标任务 |
| `failure` | string | 最近一次失败原因（无则为空串） |
| `index` | integer | 当前航点下标 |
| `loop` | boolean | 是否循环巡检 |
| `dwell_remaining` | number | 当前停留剩余秒数 |
| `remaining` | number \| null | 到当前航点的直线距离（m）；无当前航点为 `null` |
| `warnings` | Warning[] | 云台告警，最多 100 条：`{"index": int, "error": string, "id": string}` |
| `waypoints` | Waypoint[] | 航点列表，每项含 `x,y,yaw,dwell,name`，有云台配置时含 `ptu` |

### 13.8 record

`recording`（boolean）、`bag`（string，录制中为空则空串）、`disk_free_gb`（number，剩余磁盘 GB）。

### 13.9 bt

`tree`（string，当前树名 `Patrol`/`Single`）、`nodes`（对象，key 为节点 UID 字符串，值含 `state`/`elapsed`）、
`state`（string，任务状态）、`index`（integer）、`retries`（integer）、`reason`（string）、`revision`（integer）。
`GET /bt/status` 额外包含 `log` 数组，每项 `{seq, time, text, index}`（`time` 为 Unix 秒）；`/state` 中的 `bt` 不带 `log`。

### 13.10 charging（ROS 2）

| 字段 | 类型 | 说明 |
| --- | --- | --- |
| `available` | boolean | 底盘充电状态流新鲜、SDK 链路正常且上下桩服务可用 |
| `locked` | boolean | 是否处于回充/下桩流程中；锁定期间禁止普通 POST |
| `label` | string | 中文状态文案（仅供显示，不用于逻辑） |
| `map` | string | 当前重定位 PCD 的身份串；调用 `/charging/record|return` 时原样回传 |
| `name` | string | 当前地图文件名（不含扩展名） |
| `point` | object \| null | 充电点：`{"id","x","y","yaw"}`，无则 `null` |
| `attempt` | integer | 上桩尝试次数 |
| `error` | string | 当前流程的失败/待核实原因 |
| `sport` | integer | SDK 运动模式原始值 |
| `fresh` | boolean | 底盘状态是否在新鲜窗口内 |
| `record`/`return`/`cancel`/`undock`/`confirm` | boolean | 当前是否允许对应 `/charging/*` 动作 |

### 13.11 MapManifest

MapMeta 的全部字段，加上 `tile_size`（512）和 `levels` 数组。每级：

```json
{"level": 0, "scale": 1, "tiles": [
  {"x": 0, "y": 0, "width": 512, "height": 512, "key": "0/0/0/a1b2c3...", "empty": false}
]}
```

`x/y` 为整图单元格偏移，`scale` 为该级相对原始分辨率的放大倍数（2^level）；请求分块时使用 `key`。

### 13.12 SavedMap / PcdMap

`SavedMap`（`GET /maps`）：

| 字段 | 类型 | 说明 |
| --- | --- | --- |
| `name` | string | 地图名 |
| `id` | string? | yaml 中 `orion_map_id`（存在时） |
| `image` | string | 对应 pgm 文件名 |
| `width`, `height`, `resolution` | integer/integer/number | 栅格尺寸与分辨率 |
| `origin` | number[3] | `[x, y, yaw]` |
| `bytes` | integer | 文件字节数 |
| `modified` | string | 本地时间 `YYYY-MM-DD HH:MM` |
| `paired` | boolean? | 是否存在同名 `.pcd` |

`PcdMap`（`GET /relocalization/maps`）：`{"name": string, "bytes": integer, "modified": string}`。

## 14. 安全与部署注意事项

- 导航目标、模式切换、底盘使能、录包和控制台扩展接口都会改变机器人行为；集成方应实现确认流程和急停兜底。
- 软件急停不替代硬件急停；`/charging/*`、SDK 自主上桩/下桩等动作尤其需要现场确认（见第 9 节）。
- 控制台 Nitro 可用 `WEB_HOST`/`WEB_PORT` 限制监听地址；确保只有可信网段能访问 `18090`，优先使用
  反向代理增加 TLS/认证。不要暴露 `18091` 和 `ORION_WEB_SOCKET`。
- `mode.navigation_available` 只是接口就绪判断，不保证物理路径安全；调用 `/goal` 前请确认真实环境和地图刷新状态。
- 重启导航栈会使状态暂时不可用；重连 WebSocket 后以首帧完整快照为准；客户端应对 `robot=null`、
  `mode.navigation_available=false` 做降级处理。
- 需要保持控制台服务（Nitro）运行：PTU 航点动作领取、`/nav-api` 反代以及 ROS 2 后端的 Unix socket 转发都依赖它。

## 15. 相关文档与实现

- [OpenAPI 3.1 规范](openapi.yaml)
- `nav-ws/src/nav_web/README.md`：接口与参数总览
- `nav-ws/src/nav_web/ros2/README.md`：璇玑 ROS 2 后端与一键回充操作/安全说明
- `deploy/README.md`：服务、端口和启动配置
- `web/console/README.md`：控制台页面和相机/云台接口
