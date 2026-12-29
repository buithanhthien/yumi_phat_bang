"""Hinh hoc giua Yumi, camera va tag. Khong phu thuoc ROS/Qt de test rieng duoc."""
import math

import numpy as np


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def matrix(translation, quaternion):
    """Ma tran 4x4 tu (x, y, z) va quaternion (x, y, z, w)."""
    x, y, z, w = quaternion
    m = np.eye(4)
    m[:3, :3] = [[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                 [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                 [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]]
    m[:3, 3] = translation
    return m


def wall_tag(odom_tag):
    """(x, y, z, yaw) cua tag; yaw la huong tu tuong nhin ra (truc z cua tag)."""
    out = odom_tag[:3, 2]
    return (*odom_tag[:3, 3], math.atan2(out[1], out[0]))


def blend(old, new, gain):
    """Loc thong thap vi tri tag de bot rung."""
    if old is None:
        return new
    pos = [a + gain * (b - a) for a, b in zip(old[:3], new[:3])]
    return (*pos, wrap(old[3] + gain * wrap(new[3] - old[3])))


def robot_pose(odom_base, tag, tail=0.5):
    """Tu the xe so voi tag: (duoi cach tuong, lech ngang, goc lech).

    lech ngang > 0: dung nhin vao tuong thi giua duoi xe nam ben PHAI tag.
    goc lech = 0: duoi xe huong thang vao tuong.
    """
    yaw = math.atan2(odom_base[1, 0], odom_base[0, 0])
    dx = odom_base[0, 3] - tail * math.cos(yaw) - tag[0]
    dy = odom_base[1, 3] - tail * math.sin(yaw) - tag[1]
    c, s = math.cos(tag[3]), math.sin(tag[3])
    return c * dx + s * dy, -s * dx + c * dy, wrap(yaw - tag[3])


def why_lost(odom_camera, tag, k, width, height, half=(0.05, 0.05), min_pixels=16):
    """Doan ly do khong thay tag bang cach chieu 4 goc to giay (da nho) len anh.

    half: nua be ngang va nua be cao (m).
    """
    c, s = math.cos(tag[3]), math.sin(tag[3])
    corners = [(tag[0] - s * a, tag[1] + c * a, tag[2] + b, 1.0)
               for a in (-half[0], half[0]) for b in (-half[1], half[1])]
    p = np.linalg.inv(odom_camera) @ np.array(corners).T
    if (p[2] < 0.02).any():
        return 'camera không hướng về phía tag'
    u, v = k[0] * p[0] / p[2] + k[2], k[4] * p[1] / p[2] + k[5]
    sides = [name for name, out in (('trái', u.min() < 0), ('phải', u.max() > width),
                                    ('trên', v.min() < 0), ('dưới', v.max() > height)) if out]
    if sides:
        return 'tag bị cắt ở mép ' + ', '.join(sides) + ' của ảnh'
    pixels = min(u.max() - u.min(), v.max() - v.min())
    if pixels < min_pixels:
        return f'tag quá nhỏ hoặc nhìn quá xiên, chỉ còn {pixels:.0f} pixel'
    return 'tag vẫn trong khung hình, có thể bị che hoặc ảnh nhòe'
