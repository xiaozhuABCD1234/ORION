# modules/ — 纯算法模块

本目录只放**不依赖 ROS** 的 C++ 库，供 `ros/src/` 的节点与插件薄适配。

| 模块 | 内容 |
| --- | --- |
| `geometry/` | 栅格、路径、代价场等基础类型 |
| `costmap_core/` | 2D 代价地图 |
| `esdf_core/` | EDT / ESDF |
| `planner_core/` | 搜索、路径检查、距离场、平滑、足迹 |
| `mppi_core/` | MPPI 轨迹工具与 ESDF 代价 |
| `path_ops/` | 路径窗口、长度、到达判定 |
| `ros2_launcher/` | 声明式启动器（M3 接入） |

约束：

- 不出现 `rclcpp`、ROS 消息头、ROS 日志。
- 每个模块保留 `BUILD.bazel` 与薄 `CMakeLists.txt`，迁移期 colcon 仍可编译。
- 测试用 gtest，打 `orion_unit_test` 标签。
