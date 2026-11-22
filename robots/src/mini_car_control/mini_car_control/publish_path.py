"""把命令行 [[x,y], ...] 转成 ROS nav_msgs/Path。"""
import argparse
import json
import math
import time

import rclpy
from rclpy.node import Node
from rclpy.utilities import remove_ros_args
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Path


def main(args=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--points', required=True, help='例如 [[5,-4.5],[4,-4.5],[3,-4.5]]；[] 取消')
    parser.add_argument('--frame', default='nuwa_field')
    options = parser.parse_args(remove_ros_args(args=args)[1:])
    points = json.loads(options.points)
    if not isinstance(points, list) or any(not isinstance(p, list) or len(p) != 2 or
            any(not isinstance(v, (int, float)) or not math.isfinite(v) for v in p) for p in points):
        parser.error('points 必须是有限数值组成的 [[x,y], ...]')
    rclpy.init(args=args)
    node = Node('publish_path')
    pub = node.create_publisher(Path, '/path', 10)
    message = Path()
    message.header.frame_id = options.frame
    for x, y in points:
        pose = PoseStamped()
        pose.header.frame_id = options.frame
        pose.pose.position.x, pose.pose.position.y = float(x), float(y)
        pose.pose.orientation.w = 1.0
        message.poses.append(pose)
    deadline = time.monotonic()+5
    while pub.get_subscription_count() == 0 and time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.1)
    if pub.get_subscription_count() == 0:
        node.get_logger().error('没有 /path 订阅者；请先启动 pure_pursuit。路径未发送。')
        node.destroy_node()
        rclpy.shutdown()
        raise SystemExit(1)
    # 只发一次，避免每次重发导致跟踪进度重置。
    message.header.stamp = node.get_clock().now().to_msg()
    pub.publish(message)
    node.get_logger().info('已发送 %d 个路径点，frame=%s' % (len(points), options.frame))
    deadline = time.monotonic()+0.5
    while time.monotonic() < deadline:
        rclpy.spin_once(node, timeout_sec=0.05)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
