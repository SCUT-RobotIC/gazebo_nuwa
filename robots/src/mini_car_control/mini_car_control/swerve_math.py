"""舵轮最短转角：允许驱动轮反转，避免方向跨 ±π 时整圈打舵。"""

import math


def wheel_command(vx, vy, radius, last_angle):
    speed = math.hypot(vx, vy) / radius
    if speed < 1e-5:
        return last_angle, 0.0
    requested = math.atan2(vy, vx)
    delta = math.atan2(math.sin(requested - last_angle), math.cos(requested - last_angle))
    if abs(delta) > math.pi / 2:
        delta = math.atan2(math.sin(delta + math.pi), math.cos(delta + math.pi))
        speed = -speed
    return last_angle + delta, speed
