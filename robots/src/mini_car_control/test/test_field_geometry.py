"""场地图形与定位对齐的几何验证。"""
import math
from pathlib import Path

import pytest

from mini_car_control.field_geometry import alignment, apply_alignment, load_shapes, pose_matrix, transform


def test_rotation_and_translation_alignment():
    world_pose = (4.5, -4.7, math.pi)
    map_pose = (0.2, -0.1, 0.3)
    offset = alignment(world_pose, map_pose)
    assert apply_alignment(world_pose[:2], offset) == pytest.approx(map_pose[:2])
    # 同一辆车前方 1 米的点，在两个坐标系下的表达必须一致。
    front_world = (4.5+math.cos(math.pi), -4.7+math.sin(math.pi))
    front_map = (0.2+math.cos(0.3), -0.1+math.sin(0.3))
    assert apply_alignment(front_world, offset) == pytest.approx(front_map)


def test_inclined_box_projection_and_source_geometry():
    tf = pose_matrix('1 2 3 0 1.5707963267948966 0')
    assert transform(tf, (1, 0, 0)) == pytest.approx((1, 2, 2))
    root = Path(__file__).resolve().parents[4]
    shapes = load_shapes(root/'field/worlds/nuwa_field.sdf')
    assert shapes
    assert max(max(x for x, _ in polygon)-min(x for x, _ in polygon)
               for _, polygon, _ in shapes) == pytest.approx(11.0)
    assert any(top > 1.0 for top, _, _ in shapes)
    assert all(len(polygon) >= 3 and len(color) == 4 for _, polygon, color in shapes)
