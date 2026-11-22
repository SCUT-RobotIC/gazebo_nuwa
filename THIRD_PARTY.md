# 来源与许可说明

本次整理保留现有来源和许可证，不为全部代码重新指定统一授权。

| 内容 | 来源或声明 | 现有许可文件/状态 |
|---|---|---|
| Mid-360 扫描轨迹 `mid360.csv` | Livox 官方 `Livox-SDK/livox_laser_simulation`；来源提交见 patterns/README.md | MIT，保留 `robots/src/mid360_sim/patterns/LICENSE.livox` |
| `mini_car` 包 | 仓库已有机器人模型与启动文件 | package.xml 声明 Apache-2.0，保留该包 LICENSE |
| `mid360_sim` 插件 | 仓库已有插件 | package.xml 声明 MIT；不把数据许可证自动当成插件全部代码的版权声明 |
| `mini_car_control` 包 | 仓库已有及后续控制代码 | 原许可字段为 TODO，尚待权利人确认 |
| GLIM、GTSAM 等 | 外部安装依赖，本仓库不包含其算法构建产物 | 按各上游项目许可证使用 |
| ROS 2、Gazebo、ros_gz | 外部安装依赖 | 按各上游项目许可证使用 |

本仓库尚无覆盖全部源码、场地和文档的统一 LICENSE。不能依据某一个子目录的许可证推断整个仓库的许可。
扫描轨迹详细来源见 [patterns/README.md](robots/src/mid360_sim/patterns/README.md)。
