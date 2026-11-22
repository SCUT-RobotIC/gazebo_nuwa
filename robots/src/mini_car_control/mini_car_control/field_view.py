"""RViz 场地俯视图、场地坐标方向和车头标记；不发布控制指令或定位 TF。"""
from collections import deque
import math

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, qos_profile_sensor_data
from rclpy.time import Time
from rclpy.clock import JumpThreshold
from rclpy.duration import Duration
from geometry_msgs.msg import Point, PoseStamped
from nav_msgs.msg import Odometry
from visualization_msgs.msg import Marker, MarkerArray
import tf2_ros

from .field_geometry import load_shapes, alignment, apply_alignment
from .pure_pursuit import yaw_of


class FieldView(Node):
    def __init__(self):
        super().__init__('field_view')
        self.declare_parameter('frame', 'nuwa_field')
        self.declare_parameter('world_file', '')
        self.declare_parameter('pose_topic', '/pure_pursuit/pose')
        self.frame = self.get_parameter('frame').value
        if self.frame not in ('nuwa_field', 'map'):
            raise ValueError('场地视图 frame 只支持 nuwa_field 或 map')
        self.shapes = load_shapes(self.get_parameter('world_file').value)
        self.offset = (0.0, 0.0, 0.0) if self.frame == 'nuwa_field' else None
        self.history = deque(maxlen=300)
        self.pose = None
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.field_pub = self.create_publisher(MarkerArray, '/field_view/field', qos)
        self.car_pub = self.create_publisher(MarkerArray, '/field_view/car', 10)
        self.create_subscription(Odometry, '/mini_car/odom', self.on_odom, qos_profile_sensor_data)
        self.create_subscription(PoseStamped, self.get_parameter('pose_topic').value, self.on_pose, 10)
        self.cached_field = None
        self.last_field_publish = None
        self.jump_handle = self.get_clock().create_jump_callback(
            JumpThreshold(min_forward=None, min_backward=Duration(nanoseconds=-1), on_clock_change=True),
            post_callback=self.on_time_jump)
        self.create_timer(0.1, self.update)
        if self.offset is None:
            self.get_logger().info('请保持小车静止：等待同一时刻的仿真位姿和 GLIM TF 对齐场地图形。')

    def on_odom(self, msg):
        if msg.header.frame_id == 'nuwa_field' and msg.child_frame_id == 'base_link':
            self.history.append(msg)

    def on_pose(self, msg):
        if msg.header.frame_id == self.frame:
            self.pose = msg

    def on_time_jump(self, jump):
        self.history.clear()
        self.pose = None
        self.offset = (0.0, 0.0, 0.0) if self.frame == 'nuwa_field' else None
        self.cached_field = None
        self.last_field_publish = None
        clear = self.marker(0, Marker.CUBE)
        clear.action = Marker.DELETEALL
        self.field_pub.publish(MarkerArray(markers=[clear]))
        self.car_pub.publish(MarkerArray(markers=[clear]))
        self.get_logger().warn('仿真时钟变化：已清除旧显示对齐，等待新数据恢复场地。')

    def calibrate(self):
        for msg in reversed(self.history):
            age = (self.get_clock().now()-Time.from_msg(msg.header.stamp)).nanoseconds/1e9
            if not 0 <= age <= 1.0:
                continue
            v, w = msg.twist.twist.linear, msg.twist.twist.angular
            if math.hypot(v.x, v.y) > 0.04 or abs(w.z) > 0.08:
                continue
            try:
                tf = self.tf_buffer.lookup_transform('map', 'base_link', Time.from_msg(msg.header.stamp))
                p = msg.pose.pose
                t = tf.transform
                self.offset = alignment((p.position.x, p.position.y, yaw_of(p.orientation)),
                                        (t.translation.x, t.translation.y, yaw_of(t.rotation)))
            except (tf2_ros.TransformException, ValueError):
                continue
            self.get_logger().info('场地图形已对齐并固定；仿真真值仅用于显示标定，不输入 GLIM 或控制器。')
            return

    def marker(self, index, kind, dynamic=False):
        marker = Marker()
        marker.header.frame_id = self.frame
        # 0 时间戳：这些二维标记已用同一个固定坐标系表达。
        marker.ns = 'car_heading' if dynamic else 'competition_field'
        marker.id, marker.type = index, kind
        marker.action = Marker.ADD
        marker.pose.orientation.w = 1.0
        marker.color.a = 1.0
        if dynamic:
            marker.lifetime.sec = 1
        return marker

    def point(self, xy, z):
        p = Point()
        p.x, p.y, p.z = float(xy[0]), float(xy[1]), float(z)
        return p

    def label(self, index, text, xy, size=0.35, dynamic=False):
        marker = self.marker(index, Marker.TEXT_VIEW_FACING, dynamic)
        marker.text = text
        marker.pose.position = self.point(xy, 0.5 if dynamic else 0.12)
        marker.scale.z = size
        marker.color.r = marker.color.g = marker.color.b = 1.0
        return marker

    def field_markers(self):
        markers = []
        for index, (_, polygon, rgba) in enumerate(self.shapes):
            marker = self.marker(index, Marker.TRIANGLE_LIST)
            marker.scale.x = marker.scale.y = marker.scale.z = 1.0
            marker.color.r, marker.color.g, marker.color.b = rgba[:3]
            # 逐层投影到平面：保留台阶/平台的遮盖顺序，但不挡住小车与路径。
            z = 0.01+index*0.0001
            for i in range(1, len(polygon)-1):
                for xy in (polygon[0], polygon[i], polygon[i+1]):
                    marker.points.append(self.point(apply_alignment(xy, self.offset), z))
            markers.append(marker)
        for i, (text, xy) in enumerate((('NORTH +Y', (0, 6.2)), ('SOUTH -Y / RED', (0, -6.2)),
                                        ('EAST +X', (6.5, 0)), ('WEST -X', (-6.5, 0)),
                                        ('FIELD CENTER (0,0)', (0, -0.5)),
                                        ('RAMP: +X UP / -X DOWN', (-1.0,-4.4)),
                                        ('RAMP: +X UP / -X DOWN', (-1.0,4.4)))):
            markers.append(self.label(1000+i, text, apply_alignment(xy, self.offset)))
        for i, (tip, rgb, text) in enumerate((((-4.8, -6.8), (1.0, 0.2, 0.2), '+X'),
                                              ((-6.8, -4.8), (0.2, 1.0, 0.2), '+Y'))):
            marker = self.marker(1010+i, Marker.ARROW)
            marker.points = [self.point(apply_alignment(p, self.offset), 0.1)
                             for p in ((-6.8, -6.8), tip)]
            marker.scale.x, marker.scale.y, marker.scale.z = 0.05, 0.2, 0.3
            marker.color.r, marker.color.g, marker.color.b = rgb
            markers.append(marker)
            markers.append(self.label(1020+i, text, apply_alignment(tip, self.offset), 0.3))
        return MarkerArray(markers=markers)

    def car_markers(self):
        p = self.pose.pose
        yaw = yaw_of(p.orientation)
        x, y = p.position.x, p.position.y
        c, s = math.cos(yaw), math.sin(yaw)
        def local(a, b):
            return x+c*a-s*b, y+s*a+c*b
        arrow = self.marker(0, Marker.ARROW, True)
        arrow.points = [self.point((x, y), 0.3), self.point(local(1, 0), 0.3)]
        arrow.scale.x, arrow.scale.y, arrow.scale.z = 0.09, 0.28, 0.35
        arrow.color.r, arrow.color.g, arrow.color.b = 0.1, 0.85, 1.0
        body = self.marker(1, Marker.LINE_STRIP, True)
        body.scale.x = 0.04
        body.color.r, body.color.g, body.color.b = 1.0, 0.9, 0.1
        body.points = [self.point(local(a, b), 0.25) for a, b in
                       ((0.35, 0.35), (0.35, -0.35), (-0.35, -0.35), (-0.35, 0.35), (0.35, 0.35))]
        tx, ty, angle = self.offset
        dx, dy = x-tx, y-ty
        wx, wy = math.cos(angle)*dx+math.sin(angle)*dy, -math.sin(angle)*dx+math.cos(angle)*dy
        heading = math.degrees(math.atan2(math.sin(yaw-angle), math.cos(yaw-angle)))
        return MarkerArray(markers=[arrow, body,
            self.label(2, 'FRONT', local(1.35, 0), 0.3, True),
            self.label(3, 'field (%.2f, %.2f)\nheading %.0f deg' % (wx, wy, heading), local(-0.7, 0.6), 0.25, True)])

    def update(self):
        if self.offset is None:
            self.calibrate()
        if self.offset is None:
            return
        now = self.get_clock().now().nanoseconds
        if self.cached_field is None:
            self.cached_field = self.field_markers()
        # RViz 时间跳变会清空 marker，但不会重新订阅；定期重发以恢复画面。
        if self.last_field_publish is None or now-self.last_field_publish >= 1_000_000_000:
            self.field_pub.publish(self.cached_field)
            self.last_field_publish = now
        if self.pose is not None:
            age = (self.get_clock().now()-Time.from_msg(self.pose.header.stamp)).nanoseconds/1e9
            if 0 <= age <= 0.5:
                try:
                    self.car_pub.publish(self.car_markers())
                except ValueError:
                    pass


def main(args=None):
    rclpy.init(args=args)
    node = FieldView()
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
