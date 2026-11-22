#!/usr/bin/env python3
"""检查同一 ROS 域内是否已经启动指定节点。"""
import sys
import time
import rclpy
from rclpy.node import Node

targets = set(name.strip('/') for name in sys.argv[1:])
rclpy.init(args=[])
node = Node('check_project_node_idle')
end = time.monotonic()+1.5
while time.monotonic()<end:
    rclpy.spin_once(node, timeout_sec=0.1)
active = targets.intersection(node.get_node_names())
if active:
    print('同一 ROS 域内已有节点：'+', '.join(sorted(active))+'；请先停止旧实例。')
node.destroy_node()
rclpy.shutdown()
raise SystemExit(1 if active else 0)
