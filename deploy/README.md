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
```

复用赛场先验地图时追加以下配置。最后一行可省略，此时仍在线生成二维地图。

```dotenv
NAV_STACK_RELOCALIZATION=1
NAV_STACK_RELOCALIZATION_PARAMS=/etc/orion/relocalization.yaml
NAV_STACK_REQUIRE_RELOCALIZATION=1
NAV_STACK_PRIOR_MAP_YAML=/etc/orion/arena.yaml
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

导航输出为 `/cmd_vel`，电控协议由外部桥接。先验证急停、速度方向与超时停车，详见
[真机操作](../nav-ws/README.md)。回退前先断使能并执行
`sudo systemctl disable --now "nav-stack@$USER"`，再恢复旧配置和服务。
