# config/ — 运行配置

- `visualization/orion-3d-layout.json`：Lichtblick 默认布局。
- `boards/<board>.env`：板级运行变量；`package_orion.sh` 会复制为 `orion/config/board.env`。
- 板级/机器人 profile 由 `remote/` 在部署时注入；运行期覆盖写入
  `/etc/orion/orion-board.env`、`/etc/orion/orion-nav.env` 与 `/etc/orion/orion-web.env`。

配置与代码分离：不要把机器相关路径、IP、标定文件提交到源码目录。
