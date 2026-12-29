"""Khung dock_tag tinh tu tag 6 va 7: chieu lui vao, dan nguoc, chi thay mot tag."""
import cv2
import numpy as np
import pytest

from yumi_apriltag_real.tag_geometry import matrix, robot_pose, wall_tag
from yumi_apriltag_real.tag_target import SQUARE, quaternion, solve, spacing, upright

EDGE, PLACES = 0.0494, {6: -0.0426, 7: 0.0426}
K = np.array([[604.2, 0, 419.9], [0, 604.0, 250.7], [0, 0, 1]])
# Goc tag doc tu camera D435i that cua Dae (848x480, to giay dung yen, cach khoang nua met).
REAL = {6: [[486.98, 176.84], [428.93, 177.14], [429.79, 235.39], [488.05, 234.82]],
        7: [[586.79, 175.65], [529.10, 176.18], [530.14, 234.20], [588.11, 233.58]]}


def seen(gap, lateral, yaw, noise=0.0, roll=0, ids=(6, 7)):
    """Goc tag tren anh khi giua duoi xe cach tuong gap, lech ngang lateral, xoay yaw."""
    # Camera o giua duoi xe nhin thang ra sau. Truc: x sang phai, y xuong, z vao tuong.
    c, s = np.cos(yaw), np.sin(yaw)
    turn = np.array([[c, 0, -s], [0, 1, 0], [s, 0, c]])
    rng = np.random.default_rng(1)
    out = {}
    for i in ids:
        paper = np.column_stack((SQUARE * EDGE + (PLACES[i], 0), np.zeros(4)))
        q = (paper + (-lateral, 0, gap)) @ turn.T
        uv = (q / q[:, 2:]) @ K.T
        out[i] = np.roll(uv[:, :2] + rng.normal(0, noise, (4, 2)), roll, axis=0)
    return out


@pytest.mark.parametrize('roll', [0, 1, 2, 3])      # to giay hay to tag dan xoay 0, 90, 180, 270 do
@pytest.mark.parametrize('ids', [(6, 7), (6,), (7,)])
def test_target_is_the_middle_of_the_two_tags(roll, ids):
    m, error = solve(seen(0.8, 0.05, 0.1, roll=roll, ids=ids), PLACES, EDGE, K)
    middle, _ = solve(seen(0.8, 0.05, 0.1), PLACES, EDGE, K)
    assert error < 0.01 and np.allclose(m, middle, atol=1e-3)
    assert np.linalg.norm(m[:3, 3]) == pytest.approx(np.hypot(0.8, 0.05), abs=1e-3)
    assert m[2, 2] < 0 and m[1, 1] < 0              # z huong ve camera, y huong len (nguoc truc y cua anh)


def test_lateral_sign_reaches_the_robot():
    """Xe dung ben PHAI to giay thi lech ngang phai duong, giong cua so va dock_node."""
    m, _ = solve(seen(0.8, 0.05, 0.0), PLACES, EDGE, K)
    assert m[0, 3] < 0                              # to giay nam ben trai anh
    mount = np.array([[0, 0, -1, -0.5], [1, 0, 0, 0], [0, -1, 0, 0], [0, 0, 0, 1.0]])
    gap, lateral, yaw = robot_pose(np.eye(4), wall_tag(mount @ m), 0.5)
    assert (gap, lateral, yaw) == pytest.approx((0.8, 0.05, 0.0), abs=1e-3)


def test_real_detections():
    m, error = solve(REAL, PLACES, EDGE, K)
    assert error < 0.3 and m[2, 3] == pytest.approx(0.512, abs=0.005)
    assert spacing(REAL, 6, 7, EDGE) == pytest.approx(0.0852, abs=0.001)
    six, _ = solve({6: REAL[6]}, PLACES, EDGE, K)
    assert np.allclose(six[:3, 3], m[:3, 3], atol=0.004)        # mot tag van ra cung mot dich


def test_wrong_spacing_is_measured():
    found = seen(0.6, 0.0, 0.2)
    _, error = solve(found, {6: -0.05, 7: 0.05}, EDGE, K)
    assert error > 0.5 and spacing(found, 6, 7, EDGE) == pytest.approx(0.0852, abs=1e-4)


def test_unknown_or_tilted_tags_are_ignored():
    assert solve({3: REAL[6]}, PLACES, EDGE, K) is None
    diamond = [(0, 10), (10, 0), (0, -10), (-10, 0)]
    assert upright(diamond) is None and solve({6: diamond}, PLACES, EDGE, K) is None


def test_quaternion():
    turn = cv2.Rodrigues(np.array([0.3, 2.9, -0.4]))[0]
    m = np.eye(4)
    m[:3, :3] = turn
    assert np.allclose(matrix((0, 0, 0), quaternion(m))[:3, :3], turn)
