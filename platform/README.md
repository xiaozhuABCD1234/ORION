# platform/ — 板级适配

只放与具体硬件/板卡相关的代码与数据，被 `modules/` 或 `ros/src/` 依赖。

- `astrall/`：璇玑底盘厂商 SDK 适配（规划位；当前桥接在 `ros/src/astrall_hardware`）。
- `m20/`：M20 底盘厂商 SDK 适配（规划位；当前桥接在 `ros/src/m20_hardware`）。

约束：

- 不依赖 ROS 业务逻辑；需要 ROS 时通过 `ros/src/` 的薄包暴露。
- 板级差异优先放运行配置（`config/`、`remote/` profile），不要复制整棵依赖树。
