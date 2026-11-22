# GLIM 定位评估

按[完整启动步骤](完整启动步骤.md)启动 Gazebo 和 GLIM，保持小车静止，等待日志出现“评估坐标已固定”。
GLIM 启动脚本会同时启动定位评估节点。

## 在 RViz 查看

打开定位评估专用 RViz。

```bash
bash ~/gazebo/gazebo_nuwa/tools/run_localization_rviz.sh
```

| 显示项 | 含义 |
|---|---|
| `GLIM trajectory (magenta)` | 品红色的 GLIM 估计轨迹 |
| `Gazebo truth trajectory (green)` | 转换到同一评估坐标系的绿色 Gazebo 真值轨迹 |
| `Localization error` | 位置误差、累计 RMSE、朝向误差和样本年龄 |
| `GLIM live aligned scans` | 已经变换到地图坐标系的实时扫描 |
| `GLIM global point map` | GLIM 累积生成的全局点云 |

全局点云可能需要小车移动并形成子图后才出现。刚初始化时，可以先观察实时扫描。
想同时看场地、前瞻点和路径时，用完整启动步骤中的跟踪 RViz。

## 计算和查看定位误差

评估节点在相同时间戳查询 GLIM 的 `map → base_link`，与 `/mini_car/odom` 对比。
第一次静止时固定两个坐标系间的二维变换，后续不会用真值不断纠正它。
比较的是平面位置和朝向，不把两套系统不同的高度原点直接当作 Z 误差。

```text
定位误差 = GLIM 估计位置 − 固定对齐后的 Gazebo 真值位置
RMSE = 整段位置误差平方的平均值再开平方
```

使用 GLIM 模式时，Pure Pursuit 通过 TF 获取反馈位姿。试跑底盘时也可以选择 Gazebo 里程计模式。

CSV 自动保存在：

```text
~/gazebo/gazebo_nuwa/outputs/localization/
```

实时查看统计：

```bash
source ~/gazebo/gazebo_nuwa/tools/env.sh
ros2 topic echo /localization/metrics
```

将最近一次记录画成曲线：

```bash
PYTHONNOUSERSITE=1 /usr/bin/python3 \
  ~/gazebo/gazebo_nuwa/tools/plot_localization.py
```

结果默认保存在 `outputs/plots/glim_comparison.png` 和 `outputs/plots/summary.json`。
JSON 同时给出包含静止样本的 RMSE，以及平移速度大于 0.02 m/s 时的 RMSE。
评估静止占比很高时，不能只看整段平均值来判断运动定位质量。
