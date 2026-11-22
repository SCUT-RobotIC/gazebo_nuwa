"""路径 /path + 定位 → /cmd_vel。支持 Gazebo 真值里程计或 GLIM TF。"""
import math
import time

import rclpy
from rclpy.node import Node
from rclpy.time import Time
from rclpy.clock import JumpThreshold
from rclpy.duration import Duration
from rclpy.qos import QoSProfile, DurabilityPolicy
from geometry_msgs.msg import Twist, PointStamped, PoseStamped
from nav_msgs.msg import Path, Odometry
from std_msgs.msg import String
import tf2_ros

from .pursuit_math import Pursuit


def yaw_of(q):
    if not all(math.isfinite(v) for v in (q.x, q.y, q.z, q.w)):
        raise ValueError('定位四元数含非有限数值')
    if abs(q.x*q.x+q.y*q.y+q.z*q.z+q.w*q.w-1) > 0.05:
        raise ValueError('定位四元数未归一化')
    if 1-2*(q.x*q.x+q.y*q.y) < math.cos(0.6):
        raise ValueError('车身倾斜过大，请检查碰撞或翻车，复位后重新发路径')
    return math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z))


class PurePursuit(Node):
    def __init__(self):
        super().__init__('pure_pursuit')
        defaults = {'pose_source': 'odom', 'frame': 'nuwa_field', 'base_frame': 'base_link',
                    'odom_topic': '/mini_car/odom', 'lookahead': 0.5, 'max_speed': 0.4,
                    'max_angular': 0.8, 'goal_tolerance': 0.10, 'max_path_error': 2.0,
                    'pose_timeout': 0.5, 'control_rate': 20.0}
        for key, value in defaults.items():
            self.declare_parameter(key, value)
        self.cfg = {key: self.get_parameter(key).value for key in defaults}
        if self.cfg['pose_source'] not in ('odom', 'tf'):
            raise ValueError('pose_source 只能是 odom 或 tf')
        for key in ('pose_timeout', 'control_rate'):
            if not math.isfinite(self.cfg[key]) or self.cfg[key] <= 0:
                raise ValueError(key+' 必须为有限正数')
        self.route = None
        self.goal_yaw = None
        self.final_alignment = False
        self.pose = None
        self.pose_received = None
        self.last_state = None
        self.cmd = self.create_publisher(Twist, '/cmd_vel', 10)
        self.status = self.create_publisher(String, '/pure_pursuit/status', 10)
        self.target_pub = self.create_publisher(PointStamped, '/pure_pursuit/target', 10)
        self.pose_pub = self.create_publisher(PoseStamped, '/pure_pursuit/pose', 10)
        path_qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.path_pub = self.create_publisher(Path, '/pure_pursuit/path', path_qos)
        # volatile 订阅兼容普通发布者，也能接收持续运行的 transient-local 发布者的新消息。
        self.create_subscription(Path, '/path', self.on_path, 10)
        self.create_subscription(PoseStamped, '/goal_pose', self.on_goal, 10)
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        if self.cfg['pose_source'] == 'odom':
            self.create_subscription(Odometry, self.cfg['odom_topic'], self.on_odom,
                                     rclpy.qos.qos_profile_sensor_data)
        self.jump_handle = self.get_clock().create_jump_callback(
            JumpThreshold(min_forward=None, min_backward=Duration(nanoseconds=-1), on_clock_change=True),
            post_callback=self.on_time_jump)
        self.create_timer(1/self.cfg['control_rate'], self.control)
        self.get_logger().info('等待 /path 或 RViz /goal_pose；定位=%s，路径坐标系=%s' %
                               (self.cfg['pose_source'], self.cfg['frame']))

    def say(self, state):
        if state != self.last_state:
            self.status.publish(String(data=state))
            self.get_logger().info(state)
            self.last_state = state

    def on_time_jump(self, jump):
        self.route = None
        self.goal_yaw = None
        self.final_alignment = False
        self.pose = None
        self.pose_received = None
        self.cmd.publish(Twist())
        empty = Path()
        empty.header.frame_id = self.cfg['frame']
        self.path_pub.publish(empty)
        self.say('clock_reset: 已停车并取消旧目标，请等待定位恢复后重新给目标')

    def on_path(self, msg):
        self.route = None
        self.goal_yaw = None
        self.final_alignment = False
        self.cmd.publish(Twist())
        empty = Path()
        empty.header.frame_id = self.cfg['frame']
        self.path_pub.publish(empty)
        if msg.header.frame_id != self.cfg['frame']:
            self.say('rejected_frame: 路径必须使用 '+self.cfg['frame'])
            return
        if not msg.poses:
            self.say('cancelled')
            return
        if any(p.header.frame_id not in ('', self.cfg['frame']) for p in msg.poses):
            self.say('rejected_frame: 路径点坐标系不一致')
            return
        try:
            self.route = Pursuit([(p.pose.position.x, p.pose.position.y) for p in msg.poses],
                                 self.cfg['lookahead'], self.cfg['max_speed'],
                                 self.cfg['max_angular'], self.cfg['goal_tolerance'],
                                 self.cfg['max_path_error'])
        except ValueError as error:
            self.say('invalid_path: '+str(error))
            return
        self.path_pub.publish(msg)
        self.say('path_received')

    def on_goal(self, msg):
        # RViz 的 2D Goal Pose：当前位姿到目标位置形成一条直线路径。
        self.route = None
        self.goal_yaw = None
        self.final_alignment = False
        self.cmd.publish(Twist())
        path = Path()
        path.header.frame_id = self.cfg['frame']
        path.header.stamp = self.get_clock().now().to_msg()
        self.path_pub.publish(path)
        if msg.header.frame_id != self.cfg['frame']:
            self.say('rejected_goal_frame: RViz Fixed Frame 必须为 '+self.cfg['frame'])
            return
        try:
            x, y, _ = self.read_pose()
            goal_yaw = yaw_of(msg.pose.orientation)
            gx, gy = msg.pose.position.x, msg.pose.position.y
            if not all(math.isfinite(v) for v in (gx, gy)):
                raise ValueError('目标位置不是有限数值')
        except (tf2_ros.TransformException, ValueError) as error:
            self.say('rejected_goal: '+str(error))
            return
        start = PoseStamped()
        start.header = path.header
        start.pose.position.x, start.pose.position.y = x, y
        start.pose.orientation.w = 1.0
        path.poses = [start, msg]
        if math.hypot(gx-x, gy-y) > self.cfg['goal_tolerance']:
            self.on_path(path)
            if self.route is None:
                return
        else:
            self.path_pub.publish(path)
            self.final_alignment = True
        self.goal_yaw = goal_yaw
        self.say('goal_received')

    def on_odom(self, msg):
        if msg.header.frame_id != self.cfg['frame'] or msg.child_frame_id != self.cfg['base_frame']:
            self.pose = None
            self.say('rejected_odom_frame')
            return
        self.pose = msg.pose.pose
        self.pose_stamp = msg.header.stamp
        self.pose_received = time.monotonic()

    def read_pose(self):
        if self.cfg['pose_source'] == 'tf':
            transform = self.tf_buffer.lookup_transform(self.cfg['frame'], self.cfg['base_frame'], Time())
            age = (self.get_clock().now()-Time.from_msg(transform.header.stamp)).nanoseconds/1e9
            if age > self.cfg['pose_timeout'] or age < -0.1:
                raise ValueError('TF 时间戳过期或超前')
            t = transform.transform
            return t.translation.x, t.translation.y, yaw_of(t.rotation)
        if self.pose is None or self.pose_received is None:
            raise ValueError('尚无里程计')
        age = (self.get_clock().now()-Time.from_msg(self.pose_stamp)).nanoseconds/1e9
        if time.monotonic()-self.pose_received > self.cfg['pose_timeout'] or age > self.cfg['pose_timeout'] or age < -0.1:
            raise ValueError('里程计过期或时钟不一致')
        return self.pose.position.x, self.pose.position.y, yaw_of(self.pose.orientation)

    def control(self):
        try:
            x, y, yaw = self.read_pose()
        except (tf2_ros.TransformException, ValueError) as error:
            if self.route is not None or self.final_alignment:
                self.cmd.publish(Twist())
                self.say('waiting_pose: '+str(error))
            return
        current = PoseStamped()
        current.header.frame_id = self.cfg['frame']
        current.header.stamp = self.get_clock().now().to_msg()
        current.pose.position.x, current.pose.position.y = x, y
        current.pose.orientation.z, current.pose.orientation.w = math.sin(yaw/2), math.cos(yaw/2)
        self.pose_pub.publish(current)
        if self.final_alignment:
            error = math.atan2(math.sin(self.goal_yaw-yaw), math.cos(self.goal_yaw-yaw))
            cmd = Twist()
            if abs(error) <= 0.1:
                self.final_alignment = False
                self.goal_yaw = None
                self.say('arrived')
            else:
                cmd.angular.z = max(-self.cfg['max_angular'], min(self.cfg['max_angular'], 1.5*error))
                self.say('aligning_goal')
            self.cmd.publish(cmd)
            return
        if self.route is None:
            return
        try:
            v, w, target, state = self.route.step(x, y, yaw)
        except ValueError as error:
            self.cmd.publish(Twist())
            self.say('waiting_pose: '+str(error))
            return
        cmd = Twist()
        cmd.linear.x, cmd.angular.z = v, w
        self.cmd.publish(cmd)
        point = PointStamped()
        point.header.frame_id = self.cfg['frame']
        point.header.stamp = self.get_clock().now().to_msg()
        point.point.x, point.point.y = target
        self.target_pub.publish(point)
        if state == 'arrived':
            self.route = None
            if self.goal_yaw is not None:
                self.final_alignment = True
                state = 'aligning_goal'
        self.say(state)


def main(args=None):
    rclpy.init(args=args)
    node = PurePursuit()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if rclpy.ok():
            node.cmd.publish(Twist())
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
