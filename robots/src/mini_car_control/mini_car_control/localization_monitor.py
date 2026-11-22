"""用同一时间戳比较 GLIM TF 与仿真真值；真值只用于评估，不发布定位 TF。"""
from collections import deque
import csv
from datetime import datetime
import json
import math
from pathlib import Path as FilePath

import rclpy
from rclpy.clock import JumpThreshold
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry, Path
from std_msgs.msg import String
from visualization_msgs.msg import Marker
import tf2_ros

from .field_geometry import alignment, apply_alignment
from .pure_pursuit import yaw_of


class LocalizationMonitor(Node):
    def __init__(self):
        super().__init__('localization_monitor')
        self.declare_parameter('output_dir', '')
        self.declare_parameter('max_samples', 10000)
        self.limit = int(self.get_parameter('max_samples').value)
        self.history = deque(maxlen=300)
        self.offset = None
        self.last_stamp = -1
        self.count = 0
        self.sum_squared = self.sum_heading_squared = self.max_error = 0.0
        self.tf_buffer = tf2_ros.Buffer()
        self.listener = tf2_ros.TransformListener(self.tf_buffer, self)
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.truth_pub = self.create_publisher(Path, '/localization/truth_path', qos)
        self.glim_pub = self.create_publisher(Path, '/localization/glim_path', qos)
        self.pose_pub = self.create_publisher(PoseStamped, '/localization/pose', 10)
        self.stats_pub = self.create_publisher(String, '/localization/metrics', qos)
        self.text_pub = self.create_publisher(Marker, '/localization/metrics_text', 10)
        self.truth_path, self.glim_path = Path(), Path()
        self.truth_path.header.frame_id = self.glim_path.header.frame_id = 'map'
        self.create_subscription(Odometry, '/mini_car/odom', self.on_odom, qos_profile_sensor_data)
        directory = self.get_parameter('output_dir').value
        self.csv_file = None
        self.writer = None
        if directory:
            folder = FilePath(directory)
            folder.mkdir(parents=True, exist_ok=True)
            filename = folder/('localization_'+datetime.now().strftime('%Y%m%d_%H%M%S_%f')+'.csv')
            self.csv_file = filename.open('w', newline='')
            self.writer = csv.writer(self.csv_file)
            self.writer.writerow(['sim_time', 'truth_x_map', 'truth_y_map', 'glim_x', 'glim_y',
                                  'position_error_m', 'heading_error_deg'])
            self.get_logger().info('定位误差记录：'+str(filename))
        self.jump_handle = self.get_clock().create_jump_callback(
            JumpThreshold(min_forward=None, min_backward=Duration(nanoseconds=-1), on_clock_change=True),
            post_callback=self.reset)
        self.create_timer(0.1, self.update)
        self.get_logger().info('等待 GLIM 与真值；初始静止时对齐一次，之后不追随真值重新对齐。')

    def on_odom(self, msg):
        if msg.header.frame_id == 'nuwa_field' and msg.child_frame_id == 'base_link':
            self.history.append(msg)

    def reset(self, jump):
        self.history.clear()
        self.offset = None
        self.last_stamp = -1
        self.count = 0
        self.sum_squared = self.sum_heading_squared = self.max_error = 0.0
        self.truth_path.poses.clear()
        self.glim_path.poses.clear()
        self.truth_pub.publish(self.truth_path)
        self.glim_pub.publish(self.glim_path)
        if self.writer:
            self.writer.writerow(['CLOCK_RESET'])
            self.csv_file.flush()

    def update(self):
        now = self.get_clock().now()
        # 当前位置只来自 GLIM，用于 RViz；即使没有真值，也不替换成真值。
        try:
            tf = self.tf_buffer.lookup_transform('map', 'base_link', Time())
            age = (now-Time.from_msg(tf.header.stamp)).nanoseconds/1e9
            if 0 <= age <= 0.8:
                pose = PoseStamped()
                pose.header = tf.header
                pose.pose.position.x = tf.transform.translation.x
                pose.pose.position.y = tf.transform.translation.y
                yaw = yaw_of(tf.transform.rotation)
                pose.pose.orientation.z, pose.pose.orientation.w = math.sin(yaw/2), math.cos(yaw/2)
                self.pose_pub.publish(pose)
        except (tf2_ros.TransformException, ValueError):
            pass
        for msg in reversed(self.history):
            stamp = Time.from_msg(msg.header.stamp)
            if stamp.nanoseconds <= self.last_stamp:
                break
            age = (now-stamp).nanoseconds/1e9
            if not 0 <= age <= 1.0:
                continue
            try:
                tf = self.tf_buffer.lookup_transform('map', 'base_link', stamp)
                t, p = tf.transform, msg.pose.pose
                world_yaw, glim_yaw = yaw_of(p.orientation), yaw_of(t.rotation)
            except (tf2_ros.TransformException, ValueError):
                continue
            if self.offset is None:
                v, w = msg.twist.twist.linear, msg.twist.twist.angular
                if math.hypot(v.x, v.y) > 0.04 or abs(w.z) > 0.08:
                    continue
                self.offset = alignment((p.position.x, p.position.y, world_yaw),
                                        (t.translation.x, t.translation.y, glim_yaw))
                self.get_logger().info('评估坐标已固定；后续误差不会被重新对齐掩盖。')
            tx, ty = apply_alignment((p.position.x, p.position.y), self.offset)
            gx, gy = t.translation.x, t.translation.y
            error = math.hypot(gx-tx, gy-ty)
            heading_error = math.atan2(math.sin(glim_yaw-world_yaw-self.offset[2]),
                                       math.cos(glim_yaw-world_yaw-self.offset[2]))
            self.last_stamp = stamp.nanoseconds
            self.count += 1
            self.sum_squared += error*error
            self.sum_heading_squared += heading_error*heading_error
            self.max_error = max(self.max_error, error)
            for path, x, y, yaw in ((self.truth_path, tx, ty, world_yaw+self.offset[2]),
                                     (self.glim_path, gx, gy, glim_yaw)):
                pose = PoseStamped()
                pose.header.frame_id, pose.header.stamp = 'map', msg.header.stamp
                pose.pose.position.x, pose.pose.position.y = float(x), float(y)
                pose.pose.position.z = 0.25
                pose.pose.orientation.z, pose.pose.orientation.w = math.sin(yaw/2), math.cos(yaw/2)
                path.poses.append(pose)
                if len(path.poses) > self.limit:
                    del path.poses[0]
                path.header.stamp = msg.header.stamp
            self.truth_pub.publish(self.truth_path)
            self.glim_pub.publish(self.glim_path)
            metrics = {'samples': self.count, 'position_error_m': error,
                       'position_rmse_m': math.sqrt(self.sum_squared/self.count),
                       'position_max_m': self.max_error,
                       'heading_error_deg': math.degrees(heading_error),
                       'heading_rmse_deg': math.degrees(math.sqrt(self.sum_heading_squared/self.count)),
                       'sample_age_s': age}
            self.stats_pub.publish(String(data=json.dumps(metrics)))
            text = Marker()
            text.header.frame_id = 'map'
            text.ns, text.id, text.type = 'localization_metrics', 0, Marker.TEXT_VIEW_FACING
            text.pose.position.x, text.pose.position.y = apply_alignment((0., -7.2), self.offset)
            text.pose.position.z = 0.6
            text.pose.orientation.w = 1.0
            text.scale.z = 0.25
            text.color.r = text.color.g = text.color.b = text.color.a = 1.0
            text.text = 'GLIM error %.3f m | RMSE %.3f m\nheading %.1f deg | age %.2f s' % (
                error, metrics['position_rmse_m'], metrics['heading_error_deg'], age)
            text.lifetime.sec = 2
            self.text_pub.publish(text)
            if self.writer:
                self.writer.writerow([stamp.nanoseconds/1e9, tx, ty, gx, gy, error, math.degrees(heading_error)])
                if self.count % 10 == 0:
                    self.csv_file.flush()
            break

    def destroy_node(self):
        if self.csv_file:
            self.csv_file.close()
        return super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = LocalizationMonitor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
