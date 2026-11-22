import math

import pytest

from mini_car_control.swerve_math import wheel_command


def test_reverse_without_turning_and_stop_holds_angle():
    angle, speed = wheel_command(-0.1, 0, 0.05, 0)
    assert abs(angle) < 1e-9 and speed == pytest.approx(-2.0)
    assert wheel_command(0, 0, 0.05, 1.2) == (1.2, 0.0)


def test_velocity_preserved_and_shortest_rotation():
    for vx, vy, last in ((0.1, 0.2, 0), (-0.1, 0.2, 1.0), (-0.2, -0.1, 3.12), (0.1, -0.01, -3.12)):
        angle, speed = wheel_command(vx, vy, 0.05, last)
        assert abs(angle - last) <= math.pi / 2 + 1e-9
        assert speed * 0.05 * math.cos(angle) == pytest.approx(vx)
        assert speed * 0.05 * math.sin(angle) == pytest.approx(vy)
