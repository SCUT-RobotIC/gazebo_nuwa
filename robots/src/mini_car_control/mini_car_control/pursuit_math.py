"""Pure Pursuit 几何计算。与 ROS 分离，便于独立验证。"""
import math


# 前瞻点几乎在正后方时，前进圆弧会绕很大的弯；先转出这个角度范围。
REAR_ALIGNMENT_ANGLE = math.radians(150)


class Pursuit:
    def __init__(self, points, lookahead=0.5, max_speed=0.4,
                 max_angular=0.8, goal_tolerance=0.10, max_error=2.0):
        values = (lookahead, max_speed, max_angular, goal_tolerance, max_error)
        if not all(math.isfinite(v) and v > 0 for v in values):
            raise ValueError('跟踪参数必须为有限正数')
        self.points = []
        for point in points:
            if len(point) != 2 or not all(math.isfinite(float(v)) for v in point):
                raise ValueError('每个路径点必须是有限的 [x, y]')
            point = tuple(map(float, point))
            if not self.points or math.dist(point, self.points[-1]) > 1e-6:
                self.points.append(point)
        if len(self.points) < 2:
            raise ValueError('至少需要两个不同的路径点')
        self.arc = [0.0]
        for a, b in zip(self.points, self.points[1:]):
            self.arc.append(self.arc[-1] + math.dist(a, b))
        self.progress = 0.0
        self.lookahead, self.max_speed, self.max_angular, self.tolerance, self.max_error = values

    def point_at(self, s):
        s = max(0.0, min(s, self.arc[-1]))
        for i in range(len(self.points)-1):
            if s <= self.arc[i+1]:
                t = (s-self.arc[i]) / (self.arc[i+1]-self.arc[i])
                a, b = self.points[i:i+2]
                return (a[0]+t*(b[0]-a[0]), a[1]+t*(b[1]-a[1]))
        return self.points[-1]

    def step(self, x, y, yaw):
        if not all(math.isfinite(v) for v in (x, y, yaw)):
            raise ValueError('定位含有非有限数值')
        nearest, next_progress = float('inf'), self.progress
        for i, (a, b) in enumerate(zip(self.points, self.points[1:])):
            if self.arc[i+1] < self.progress:
                continue
            dx, dy = b[0]-a[0], b[1]-a[1]
            t = ((x-a[0])*dx + (y-a[1])*dy)/(dx*dx+dy*dy)
            lower = max(0.0, (self.progress-self.arc[i])/(self.arc[i+1]-self.arc[i]))
            t = max(lower, min(1.0, t))
            distance = math.hypot(x-a[0]-t*dx, y-a[1]-t*dy)
            if distance < nearest:
                nearest = distance
                next_progress = self.arc[i]+t*(self.arc[i+1]-self.arc[i])
        if nearest > self.max_error:
            return 0.0, 0.0, self.point_at(self.progress), 'off_path'
        self.progress = max(self.progress, next_progress)
        goal_distance = math.dist((x, y), self.points[-1])
        remaining = self.arc[-1]-self.progress
        if remaining <= self.tolerance and goal_distance <= self.tolerance:
            return 0.0, 0.0, self.points[-1], 'arrived'
        target = self.point_at(self.progress+self.lookahead)
        dx, dy = target[0]-x, target[1]-y
        c, s = math.cos(yaw), math.sin(yaw)
        forward, lateral = c*dx+s*dy, -s*dx+c*dy
        alpha = math.atan2(lateral, forward)
        # 侧方目标（包括 90° 转弯）仍用 Pure Pursuit 的圆弧。
        if abs(alpha) > REAR_ALIGNMENT_ANGLE:
            w = max(-self.max_angular, min(self.max_angular, 1.5*alpha))
            return 0.0, w, target, 'aligning'
        distance_squared = max(dx*dx+dy*dy, 1e-9)
        curvature = 2*lateral/distance_squared
        # 靠近终点减速，急弯时减速以保持 w=v*curvature 的几何关系。
        v = min(self.max_speed, 0.8*max(remaining, goal_distance))
        if abs(curvature) > 1e-9:
            v = min(v, self.max_angular/abs(curvature))
        return v, v*curvature, target, 'tracking'
