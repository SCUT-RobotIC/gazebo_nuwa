#!/usr/bin/env python3
"""启动控制器前检查 /cmd_vel，拒绝与已有控制器抢占底盘。"""
import time
import rclpy
from rclpy.node import Node

rclpy.init()
node = Node('check_navigation_control_idle')
end = time.monotonic()+1.5
while time.monotonic() < end:
    rclpy.spin_once(node, timeout_sec=0.1)
publishers = node.get_publishers_info_by_topic('/cmd_vel')
if publishers:
    print('请先停止已有 /cmd_vel 控制器：'+', '.join(sorted({p.node_name for p in publishers})))
node.destroy_node()
rclpy.shutdown()
raise SystemExit(1 if publishers else 0)
