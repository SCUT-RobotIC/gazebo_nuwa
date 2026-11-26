# 迁移到 rc_2027_r2_ws：WLR-716-Mini 适配说明

这份文档只讲**实车/新工作空间要带哪些文件、雷达接口怎么接**。
Gazebo 仿真专用的文件（world、URDF、假雷达桥、传送放块）不要整套搬过去。

## 1. 代码文件在哪

### 1.1 真正要带到 rc_2027_r2_ws 的

| 路径 | 作用 |
|---|---|
| `robots/src/nuwa_interfaces/msg/TowerStatus.msg` | 8 个建塔处的结构化状态消息（0/1/2/9） |
| `robots/src/nuwa_interfaces/` | 消息包：CMakeLists/package.xml |
| `robots/src/mini_car_control/mini_car_control/tower_check.py` | **核心**：订阅两路 `LaserScan`，做高度带/扇区/回波判定，发布 `/tower_check/status` 和 `/tower_status` |
| `robots/src/mini_car_control/config/tower_check_wlr716.yaml` | WLR-716-Mini 参数：270° FOV、近场门限、`min_points=6`、安装位姿 |
| `robots/src/mini_car_control/config/tower_spots.yaml` | 建塔处坐标、检测点、作业点、自适应扇区默认值 |
| `robots/src/mini_car_control/launch/tower_check_wlr716.launch.py` | 启动 `tower_check` 并加载 WLR 参数 |
| `robots/src/mini_car_control/setup.py` / `package.xml` | 入口点、config/launch 安装规则、依赖 |

### 1.2 仿真专用，不要直接搬到实车

| 路径 | 原因 |
|---|---|
| `robots/src/mini_car/urdf/mini_car.xacro` | Gazebo 模型/传感器；已按 WLR 270° 更新，但实车 URDF 以实车为准 |
| `robots/src/mini_car/launch/mini_car.launch.py` | 启动 Gazebo、桥接、仿真时钟；实车不需要 |
| `robots/src/mini_car/models/block.sdf`、`field/` | 仿真场地/方块 |
| `mini_car_control/br_mission.py` | 决策骨架可参考，但里面用 Gazebo teleport/spawn，实车要换成导航+机械臂 |
| `mini_car_control/place_block.py` | Gazebo spawn 方块，实车不要 |
| `mini_car_control/odom_to_tf.py` | Gazebo 里程计转 TF；实车由 LIO/定位提供 `map→base_link` |
| `tools/`、`data/`、`docs/` | 测试/精度数据/报告，不是运行时依赖 |

`goto_pose.py`、`swerve_controller.py`、`teleop_wasd.py` 是否搬取决于
`rc_2027_r2_ws` 是否已经有自己的底盘控制；不要重复覆盖。

## 2. WLR-716-Mini 的接口

按公开资料，WLR-716-Mini 是单线 2D 激光雷达：

- 水平视场 **270°**，约 **±135°**，有 90° 盲区；
- 距离约 **0.05–25 m**；
- 15/25 Hz，角分辨率约 0.125°/0.25°；
- 以太网输出，ROS 驱动需把扫描转成 `sensor_msgs/LaserScan`。

不同驱动/配置的**话题名、frame_id、角度范围**可能不同。接车前先看：

```bash
ros2 topic list | grep -Ei 'scan|wj716|vanjee'
ros2 topic echo /scan_low --once | head -30
```

`LaserScan` 里重点确认：

- `angle_min` / `angle_max` 是否约为 `-2.356` / `+2.356`；
- `angle_increment` 是否与 270°/点数一致；
- `frame_id` 是不是实车 TF 里存在的雷达坐标系；
- `range_min` / `range_max` 是否包含 0.25–1.1 m 的工作区间。

## 3. 接到 tower_check

### 3.1 话题

`tower_check` 默认订阅：

```text
low_topic  = /scan_low
high_topic = /scan_high
```

如果驱动发布的是 `/wj716_base/scan` 或 `/scan`，两种做法任选：

```bash
# 方式 A：启动时改参数
ros2 run mini_car_control tower_check --ros-args \
  -p low_topic:=/scan \
  -p high_topic:=/scan_high \
  --params-file <.../tower_check_wlr716.yaml>
```

```bash
# 方式 B：在驱动 launch 里 remap
#   /scan -> /scan_low，第二台 -> /scan_high
```

### 3.2 TF/安装位置

`tower_check` 优先用 TF：

```text
base_link -> <LaserScan.frame_id>
```

实车必须先有雷达的静态 TF，例如：

```bash
ros2 run tf2_ros static_transform_publisher \
  --x <实测> --y <实测> --z <实测> \
  --frame-id base_link --child-frame-id wlr_low_link

ros2 run tf2_ros static_transform_publisher \
  --x <实测> --y <实测> --z <实测> \
  --frame-id base_link --child-frame-id wlr_high_link
```

TF 没起来时节点会用 `tower_check_wlr716.yaml` 里的 `low_x/low_y/low_dz`、
`high_x/high_y/high_dz` 兜底；**实车一定要量准**，尤其是 low 的前伸量。

### 3.3 WLR 参数

`config/tower_check_wlr716.yaml` 已设置：

```yaml
low_fov_deg: 270.0
high_fov_deg: 270.0
clip_count_to_fov: true
min_return_range: 0.25
min_points: 6
```

要点：

- **high 不再是 360°**。旧 C1 的 high 是全向；WLR 有 90° 盲区，转到盲区的
  建塔处会报 `未知`，不能报 `空`。检测点可能要多转一个朝向。
- **FOV 裁剪**：`clip_count_to_fov: true` 让统计扇区不越过 ±135°，避免把
  视场外的车体/支架回波算进目标。
- **近场门限**：`min_return_range: 0.25` 解决 low 贴近车体时的近场自回波
  （之前 C1 的 0.177 m 固定回波）。这个门限不要设到超过正常塔面距离。
- **min_points=6**：WLR 270°/811 点约 0.33°/点，比 C1 500 线密；先用 6，
  实车按误报/漏检调。不要只靠调高它，近位误报优先靠距离门限。

### 3.4 TowerStatus 结构化消息

`tower_check` 同时发布：

| 话题 | 类型 | 用途 |
|---|---|---|
| `/tower_check/status` | `std_msgs/String` | 旧接口，`br_mission` 还在用 |
| `/tower_status` | `nuwa_interfaces/msg/TowerStatus` | 新状态感知接口 |

`TowerStatus`：

```text
std_msgs/Header header
uint8 team          # 0=红, 1=蓝
uint32 seq
uint8[8] state      # index=0..7: 0=空, 1=塔基, 2=塔基+中段, 9=未知
```

- `state` 的下标就是建塔处编号；每个 spot 在 YAML 里有 `id`。
- `only_spots` 只筛部分位置时，没参与判断的 id 保持 `9`，不会误写成空。
- `team` 只用来说明 0/1 私有位的归属；2–7 公共位两边一致。
- 如果 `nuwa_interfaces` 没 build/source，节点会只发旧 String 并打印警告。

## 4. 拷贝到 rc_2027_r2_ws

假设远端工作空间是：

```text
~/rc_2027_r2_ws/
└── src/
```

从本仓库同步（会覆盖同名 `mini_car_control`，先确认目标里没有手工改动）：

```bash
cd ~/rc_2027_r2_ws
mkdir -p src/interface src/perception
rsync -a --exclude '__pycache__' \
  /path/to/gazebo_nuwa/robots/src/nuwa_interfaces \
  src/interface/
rsync -a --exclude '__pycache__' \
  /path/to/gazebo_nuwa/robots/src/mini_car_control \
  src/perception/
```

然后：

```bash
source /opt/ros/humble/setup.bash
# 先 build 消息包；mini_car_control 会 import nuwa_interfaces
colcon build --packages-select nuwa_interfaces mini_car_control --symlink-install
source install/setup.bash
```

`tower_spots.yaml` 已经一起打进 `mini_car_control/config/`，不再依赖
`robots/src/mini_car/` 这个 Gazebo 包。每个 spot 现在有 `id: 0..7`，
`TowerStatus.state` 就按这个 id 填。要换坐标表时用：

```bash
-p spots_file:=/absolute/path/to/tower_spots.yaml
```

## 5. 启动与检查

```bash
# 1) 先确认 WLR 驱动和两路 LaserScan
ros2 topic hz /scan_low
ros2 topic hz /scan_high
ros2 topic echo /scan_low --once | grep -E 'angle_min|angle_max|frame_id'

# 2) 检查 TF
ros2 run tf2_ros tf2_echo base_link wlr_low_link

# 3) 启动检测（team 按红/蓝改）
ros2 launch mini_car_control tower_check_wlr716.launch.py team:=red

# 4) 看旧字符串状态和新的结构化状态
ros2 topic echo /tower_check/status
ros2 topic echo /tower_status
ros2 interface show nuwa_interfaces/msg/TowerStatus
```

如果日志第一行不是 `tower_check v3（双雷达）`，或者订阅的不是
`/scan_low` / `/scan_high`，说明跑到了旧包/旧 install。

## 6. 当前未做的适配

- `/tower_check/status` 仍保留 `std_msgs/String`，方便兼容旧
  `br_mission`；`/tower_status` 已新增
  `nuwa_interfaces/msg/TowerStatus`（8 个 ID + 0/1/2/9 状态）。
- `br_mission.py` 没有搬成实车导航/机械臂接口；它只是仿真决策骨架。
- WLR 驱动本身不在本仓库；远端需要已有 `vanjee_driver` 或对应驱动。
- 实车安装位置、朝向、盲区方向必须实测后改 TF 和 YAML。
