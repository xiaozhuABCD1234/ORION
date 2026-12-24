# RM 哨兵部署

在主仓库根目录执行。自检会检查依赖和脚本，并临时渲染 systemd 单元。

```bash
just --justfile deploy/justfile check
just --justfile deploy/justfile build
```

## 真机启动配置

导航服务使用 `/etc/orion/nav-stack.env`，通用 ROS 参数可写入 `/etc/orion/nav-ws.env`。
先从 [哨兵模板](../nav-ws/robots/sentry/profile.example.yaml) 创建实测配置。
服务调用 `sentry_navigation.launch.py`，默认在线建图。已配置底盘名时仅接受 `sentry`。

```dotenv
NAV_STACK_PROFILE=/etc/orion/sentry.yaml
NAV_STACK_RECORD=false
NAV_STACK_WEB=false
```

需要浏览器调试时，按 [Lichtblick 部署说明](lichtblick/README.md) 启动页面并将
`NAV_STACK_WEB` 设为 `true`。导航服务重启后才会监听 8765。仅在可信局域网启用，浏览器可下发导航目标。

复用赛场先验地图时追加以下配置。最后一行可省略，此时仍在线生成二维地图。

```dotenv
NAV_STACK_RELOCALIZATION=1
NAV_STACK_RELOCALIZATION_PARAMS=/etc/orion/relocalization.yaml
NAV_STACK_REQUIRE_RELOCALIZATION=1
NAV_STACK_PRIOR_MAP_YAML=/etc/orion/arena.yaml
```

启用先验定位且要求定位成功后才发布地图 TF 时，双雷达服务默认在启动后自动发起一次定位。
单雷达仍遵循重定位 YAML 的 `map.auto_start`。双雷达可用 `NAV_STACK_DUAL_AUTO_START=true`
或 `false` 显式覆盖。选择手动触发时，请在同一 ROS 域运行以下命令，定位成功前导航会等待。

```bash
ros2 service call /relocalization/trigger std_srvs/srv/Trigger "{}"
```

## 安装与回退

仅在目标机上安装。先确认机器人已停车且电控断使能，停止原导航与独立先验定位服务。
旧版的独立可视化与先验地图服务不会由安装脚本自动清除。
安装会启用 `nav-stack@用户.service` 开机自启，当前会话需手动启动。

```bash
just --justfile deploy/justfile install-systemd
sudo systemctl start "nav-stack@$USER"
journalctl -u "nav-stack@$USER" -f
```

导航服务默认只输出 `/cmd_vel`，串口保持关闭。可在同一 ROS 域单独启动
[sentry_hardware](../nav-ws/src/sentry_hardware/README.md)，与已有电控桥接二选一。
先验证急停、速度方向与超时停车，详见
[真机操作](../nav-ws/README.md)。回退前先断使能并执行
`sudo systemctl disable --now "nav-stack@$USER"`，再恢复旧配置和服务。
