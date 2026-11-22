"""验证跟踪方向、曲率限速、终点与折线路径闭环收敛。"""
import math

import pytest

from mini_car_control.pursuit_math import Pursuit


def test_straight_and_turn_sign():
    tracker = Pursuit([(0, 0), (5, 0)])
    v, w, _, state = tracker.step(0, 0, 0)
    assert v > 0 and w == 0 and state == 'tracking'
    assert Pursuit([(0, 0), (5, 0)]).step(0, -0.1, 0)[1] > 0
    assert Pursuit([(0, 0), (5, 0)]).step(0, 0.1, 0)[1] < 0


def test_goal_behind_aligns_and_limits():
    tracker = Pursuit([(0, 0), (-2, 0)], max_angular=0.6)
    v, w, _, state = tracker.step(0, 0, 0)
    assert v == 0 and abs(w) <= 0.6 and state == 'aligning'


@pytest.mark.parametrize('angle', [60, 90, 120, -90])
def test_side_target_keeps_moving_while_turning(angle):
    heading = math.radians(angle)
    tracker = Pursuit([(0, 0), (2 * math.cos(heading), 2 * math.sin(heading))],
                      max_speed=0.3, max_angular=0.6)
    v, w, target, state = tracker.step(0, 0, 0)
    assert state == 'tracking'
    assert 0 < v <= 0.3
    assert 0 < abs(w) <= 0.6
    assert w == pytest.approx(v * 2 * target[1] / (target[0]**2 + target[1]**2))


def test_arrival_and_off_path_stop():
    tracker = Pursuit([(0, 0), (1, 0)])
    assert tracker.step(0.95, 0, 0)[:2] == (0, 0)
    assert tracker.step(1, 0, 0)[3] == 'arrived'
    assert Pursuit([(0, 0), (1, 0)]).step(0, 3, 0)[3] == 'off_path'


def test_closed_route_does_not_arrive_at_start():
    tracker = Pursuit([(0, 0), (2, 0), (2, 2), (0, 2), (0, 0)])
    assert tracker.step(0, 0, 0)[3] != 'arrived'


def test_validation_and_duplicate_points():
    with pytest.raises(ValueError):
        Pursuit([(0, 0), (0, 0)])
    with pytest.raises(ValueError):
        Pursuit([(0, 0), (float('nan'), 1)])
    with pytest.raises(ValueError):
        Pursuit([(0, 0), (1, 0)], lookahead=-1)
    assert len(Pursuit([(0, 0), (0, 0), (1, 0)]).points) == 2


def test_l_shape_converges_with_speed_limits():
    tracker = Pursuit([(0, 0), (2, 0), (2, 2)], max_speed=0.4, max_angular=0.8)
    x, y, yaw = 0.0, -0.1, math.pi
    dt = 0.02
    for _ in range(6000):
        v, w, _, state = tracker.step(x, y, yaw)
        assert 0 <= v <= 0.4 and abs(w) <= 0.8+1e-9
        x += v*math.cos(yaw)*dt
        y += v*math.sin(yaw)*dt
        yaw += w*dt
        if state == 'arrived':
            break
    assert state == 'arrived'
    assert math.hypot(x-2, y-2) <= 0.1
