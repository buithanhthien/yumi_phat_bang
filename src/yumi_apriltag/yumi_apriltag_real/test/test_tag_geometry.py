import math

import numpy as np
import pytest

from yumi_apriltag_real.tag_geometry import blend, matrix, robot_pose, wall_tag, why_lost

K = [617.0, 0, 424.0, 0, 617.0, 240.0, 0, 0, 1]
TAG = (-2.948, 0.0, 0.12, 0.0)      # tag tren tuong sau, nhin ra +x


def base(x, y, yaw):
    return matrix((x, y, 0.159), (0, 0, math.sin(yaw / 2), math.cos(yaw / 2)))


def camera(x, y, yaw):
    mount = np.array([[0, 0, -1, -0.505], [1, 0, 0, -0.0325], [0, -1, 0, -0.039], [0, 0, 0, 1.0]])
    return base(x, y, yaw) @ mount


def test_wall_tag_uses_z_axis():
    m = np.eye(4)
    m[:3, :3] = [[0, 0, 1], [1, 0, 0], [0, 1, 0]]
    m[:3, 3] = TAG[:3]
    assert wall_tag(m) == pytest.approx(TAG)


def test_robot_pose():
    assert robot_pose(base(0, 0, 0), TAG) == pytest.approx((2.448, 0, 0))
    d, lat, yaw = robot_pose(base(-1, 0.3, math.radians(10)), TAG)
    assert lat == pytest.approx(0.3 - 0.5 * math.sin(math.radians(10)))
    assert math.degrees(yaw) == pytest.approx(10)


def test_blend_wraps():
    assert abs(blend((0, 0, 0, 3.1), (0, 0, 0, -3.1), 0.5)[3]) == pytest.approx(math.pi)


@pytest.mark.parametrize('pose, text', [
    ((-2.35, 0, 0), 'trên, dưới'),
    ((-1.0, 0, math.radians(40)), 'cắt ở mép'),
    ((-1.0, 0, math.pi), 'không hướng'),
    ((3.0, 0, 0), 'quá nhỏ'),
    ((-1.5, 0, 0), 'vẫn trong khung hình'),
])
def test_why_lost(pose, text):
    assert text in why_lost(camera(*pose), TAG, K, 848, 480)
