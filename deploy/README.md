# sentry 部署

在 ORION 根目录运行以下命令。自检只检查依赖、脚本和单元渲染，不写入系统。

```bash
just --justfile deploy/justfile check
just --justfile deploy/justfile build
```

在目标机上用 `just --justfile deploy/justfile install-systemd` 安装服务。安装会启用
`nav-stack@用户.service` 开机启动。先确认底盘型号、急停与控制权配置。
先验地图服务与 Lichtblick 可视化按需启动，分别使用 `prior-map-start` 和
`lichtblick-start`。可视化通过 Foxglove 连接导航栈。

从完整版本切换时，安装脚本不会清理旧服务。先用
`sudo systemctl disable --now orion-web@$USER nav-web@$USER` 停用旧实例，
确认没有其他部署依赖后移除对应旧模板和专用 sudoers 规则，再重新安装单元。

### 先验地图重定位

需要让导航栈以先验地图重定位模式启动时，在 `/etc/orion/nav-stack.env` 追加：

```dotenv
NAV_STACK_RELOCALIZATION=1
NAV_STACK_RELOCALIZATION_PARAMS=/home/kq/Projects/ORION/nav-ws/PCD/relocalization_indoor.yaml
NAV_STACK_REQUIRE_RELOCALIZATION=1
```


修改后在安全停车状态下重启导航服务。删除上述覆盖项并重启可恢复在线建图。

## 环境变量

导航栈使用 /etc/orion/nav-stack.env，可视化使用 /etc/orion/visualizer.env。

| 变量 | 默认 | 所属单元 | 说明 |
| --- | --- | --- | --- |
| `LICHTBLICK_IMAGE` | `ghcr.io/lichtblick-suite/lichtblick:latest` | `orion-lichtblick` | 自托管 Lichtblick 容器镜像 |
| `LICHTBLICK_BIND` / `LICHTBLICK_PORT` | `0.0.0.0` / `18092` | `orion-lichtblick` | Lichtblick 网页监听地址和主机端口 |
| `FOXGLOVE_PORT` | `8765` | `nav-stack@`、`nav-prior-map@` | Foxglove bridge 端口 |
| `NAV_PRIOR_MAP_DIR` | `$NAV_WS_DIR/PCD` | `nav-prior-map@` | 先验地图目录 |
| `NAV_PRIOR_MAP_YAML` | `map_loops_cropped_1.yaml` | `nav-prior-map@` | 先验 2D 地图 |
