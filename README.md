# Nuwa Gazebo 机器人仿真

面向 Robocon 学习与实验的 ROS 2 / Gazebo Sim 项目，包含比赛场地、示例体育馆、四舵轮小车、Mid-360 激光仿真、GLIM 定位、和 Pure Pursuit 跟踪。
体育馆默认示例尺寸为 32×28×8 m，中央保留原有 11×11 m 比赛区域；不代表已核验的赛事场馆尺寸。

## 环境与安装

本项目在 **Ubuntu 22.04、ROS 2 Humble、Gazebo Harmonic（gz-sim 8）** 环境中使用。
GLIM 和匹配 Harmonic 的 `ros_gz` 是外部依赖，不包含在本仓库中。

首次使用先阅读 **[安装与依赖](docs/安装与依赖.md)**。不要直接套用面向 Gazebo Classic 或 Fortress 的安装命令。
以下示例假设仓库位于 `~/gazebo/gazebo_nuwa`；其他位置请替换路径。脚本通过自身位置寻找项目根目录。

## 选择启动方式

| 想做什么 | 使用说明 |
|---|---|
| 学习场地搭建、只看体育馆 | [体育馆入门与项目结构](docs/体育馆入门.md) |
| GLIM + Pure Pursuit，RViz 点目标 | **[四终端启动](docs/完整启动步骤.md)** |
| 查看 GLIM 点云、轨迹与定位误差 | [GLIM 定位评估](docs/GLIM定位评估.md) |
| 输入路径坐标、查看速度 | [Pure Pursuit 入门](docs/路径跟踪入门.md) |
| 关闭所有项目组件 | [停止与清理进程](docs/停止与清理进程.md) |

只观察封顶场馆（不含机器人）：

```bash
bash ~/gazebo/gazebo_nuwa/tools/launch_stadium.sh --roof
```

关闭本项目全部仿真、GLIM、Pure Pursuit、RViz 和桥接进程：

```bash
bash ~/gazebo/gazebo_nuwa/tools/stop_all.sh
# 只查看目标，不停止：
bash ~/gazebo/gazebo_nuwa/tools/stop_all.sh --dry-run
```

运行 Pure Pursuit 时，请关闭手柄、键盘或 rqt 中向 `/cmd_vel` 发送速度的程序。

## 项目结构

```text
field/
  stadium_config.json           示例体育馆尺寸与布置
  build_stadium.py              从原始场地生成体育馆 SDF
  worlds/nuwa_field*.sdf         原始比赛场地
  out/                          场地预览图片
robots/src/
  mini_car/                     小车 Xacro、传感器、整车 launch
  mini_car_control/             路径跟踪、舵轮控制、定位评估
  mid360_sim/                    Gazebo Mid-360 插件与扫描轨迹
glim/                         GLIM 配置与启动文件（算法需外部安装）
tools/                          启动、停止、检查和分析脚本
docs/                           中文教程；archive/ 为历史实验记录
```

## 数据流与速度参数

```text
Gazebo 雷达/IMU → GLIM → map/odom/base_link TF
                            ↓
                  Pure Pursuit
                            ↓
                       /cmd_vel
                            ↓
                  舵轮控制器 → Gazebo
```

- 启动时用 `max_speed`（m/s）、`max_angular`（rad/s）和 `lookahead`（m）调整跟踪。
- 侧方目标会同时产生线速度和角速度，小车可以边走边转。急弯和终点附近会减速。
- 仿真速度受实时因子影响；50% 表示一秒现实时间只推进约半秒仿真时间。

## 当前验证与限制

- 四终端 GUI 启动与停止流程已在本机验证。
- Gazebo 里程计模式下验证过一条平地直角起步路线。
- Pure Pursuit 跟踪预先给定的路径。请选择留有车身余量的平坦路线，自动绕障和自动上下坡不在当前流程中。

## 检查与测试

完成安装后，在仓库根目录执行：

```bash
source tools/env.sh
/usr/bin/python3 -m pytest robots/src/mini_car_control/test -q -m 'not linter'
/usr/bin/python3 tools/test_stop_project.py
git diff --check
```

功能测试与进程选择测试分别运行。全量 pytest 还包含 flake8/pep257，当前仍存在代码风格与 docstring 报错。
验证截图和运行结果在本地 `outputs/`，默认不上传；历史单次实验不能代表所有速度、路线和场景。

## GitHub 上传

源码、配置、教程和必要扫描轨迹应上传；`build/`、`install/`、`log/`、运行锁、bag、本地环境和 `outputs/` 已加入忽略规则。
体育馆 `nuwa_stadium*.sdf` 为生成文件，首次启动会重建，不需要手工上传。
Mid-360 的扫描 CSV 约 16.8 MB，是插件所需数据，保留在仓库中。

第三方来源和当前许可证状态见 [来源与许可说明](THIRD_PARTY.md)。
