# tools/ — 开发与离线工具

- `bazel`：Bazel 版本 shim；优先 bazelisk，其次本机 `bazel-8.4.1`。
- `scripts/bench/`：bag 回放与 Gazebo 性能基准（`tools/scripts/bench/`）。
- `scripts/fuse_maps.py`：离线点云地图融合。

这些工具不属于部署层，不随机器人发布包安装。
