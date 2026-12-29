"""Hinh hoc docking theo tag. Khong phu thuoc ROS de test rieng duoc.

Moi tu the la dict {'x','y','yaw'} trong cung mot khung co dinh (odom).
yaw cua xe la huong DAU xe. Khi lui, huong chuyen dong = yaw + pi.
yaw cua tag la huong tu tuong nhin ra (truc z cua dock_tag).
"""
from math import atan2, cos, hypot, pi, sin

import numpy as np

from yumi_apriltag_real.tag_geometry import wrap


def yaw_of(q):
    return atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def compose(a, b):
    """Tu the b (viet trong khung a) doi ra khung cua a."""
    c, s = cos(a['yaw']), sin(a['yaw'])
    return {'x': a['x'] + c * b['x'] - s * b['y'], 'y': a['y'] + s * b['x'] + c * b['y'],
            'yaw': wrap(a['yaw'] + b['yaw'])}


def relative(a, b):
    """Tu the b (cung khung voi a) viet lai trong khung a. compose(a, relative(a, b)) == b."""
    dx, dy, c, s = b['x'] - a['x'], b['y'] - a['y'], cos(a['yaw']), sin(a['yaw'])
    return {'x': c * dx + s * dy, 'y': -s * dx + c * dy, 'yaw': wrap(b['yaw'] - a['yaw'])}


def standoff(tag, tail_gap, tail):
    """Tu the base_link khi duoi xe cach tuong tail_gap va xe thang voi tag."""
    d = tail_gap + tail
    return {'x': tag['x'] + d * cos(tag['yaw']), 'y': tag['y'] + d * sin(tag['yaw']),
            'yaw': tag['yaw']}


def turned_back(pose):
    """Doi giua huong dau xe va huong chuyen dong khi lui."""
    return {'x': pose['x'], 'y': pose['y'], 'yaw': wrap(pose['yaw'] + pi)}


def dock_error(base, tag, tail):
    """(duoi cach tuong, lech ngang, goc lech), dau nhu cua so lai WASD.

    lech ngang > 0: dung nhin vao tuong thi giua duoi xe nam ben PHAI tag.
    """
    dx = base['x'] - tail * cos(base['yaw']) - tag['x']
    dy = base['y'] - tail * sin(base['yaw']) - tag['y']
    c, s = cos(tag['yaw']), sin(tag['yaw'])
    return c * dx + s * dy, -s * dx + c * dy, wrap(base['yaw'] - tag['yaw'])


def off_body(points, half_length, half_width):
    """Bo cac diem lidar nam trong than xe (khung base_link): do la xe tu thay minh."""
    return points[(np.abs(points[:, 0]) >= half_length) | (np.abs(points[:, 1]) >= half_width)]


def in_lane(point, tag, reach):
    """Diem (x, y) co nam trong dai thang truoc tag, moi ben rong reach, ma lui kieu nao cung phai di qua khong."""
    return abs(relative(tag, {'x': point[0], 'y': point[1], 'yaw': 0.0})['y']) < reach


def before_wall(base, points, half_length, half_width, gap=0.25):
    """Chi so diem gan duoi xe nhat nam TRUOC tuong, None neu sau xe chi co tuong.

    Dung khi chua thay tag nen chua biet dich: nhin thang ra sau trong be ngang than xe. Tuong la mat xa nhat, trai
    het be ngang; vat nao gan hon tuong qua gap thi co the la nguoi dang dung che tag.
    """
    c, s = cos(base['yaw']), sin(base['yaw'])
    d = points - (base['x'], base['y'])
    back = -d @ (c, s)
    behind = (back > half_length) & (np.abs(d @ (-s, c)) < half_width)
    if not behind.any():
        return None
    near = np.flatnonzero(behind & (back < np.percentile(back[behind], 80) - gap))
    return int(near[back[near].argmin()]) if len(near) >= 3 else None


def tag_bearing(base, tag, camera):
    """(goc cua tag so voi truc nhin camera, khoang cach). camera: tu the trong base_link."""
    eye = compose(base, camera)
    dx, dy = tag['x'] - eye['x'], tag['y'] - eye['y']
    return wrap(atan2(dy, dx) - eye['yaw']), hypot(dx, dy)


def tag_stays_visible(path, tag, camera, limit, half_tag):
    """Ca to tag co nam trong goc nhin ngang suot duong lui khong."""
    for xy, yaw in zip(path.xy[::5], path.yaw[::5]):
        base = {'x': xy[0], 'y': xy[1], 'yaw': wrap(yaw + pi)}
        bearing, distance = tag_bearing(base, tag, camera)
        if abs(bearing) + atan2(half_tag, distance) > limit:
            return False
    return True


class TagEstimator:
    """Trung binh co trong so vi tri tag trong odom.

    Goc cua tag doc tu xa rat rung, lai gan thi chinh xac hon nhieu, nen moi lan
    do co trong so 1/khoang_cach^4: so do gan tu dong lan at so do xa.
    """

    def __init__(self, forget=0.97, gate_xy=0.15, gate_yaw=0.45, min_samples=8):
        self.forget, self.gate_xy, self.gate_yaw = forget, gate_xy, gate_yaw
        self.min_samples = min_samples
        self.reset()

    def reset(self):
        self.count, self.weight, self.rejected = 0, 0.0, 0
        self.mean = np.zeros(4)         # x, y, cos(yaw), sin(yaw)

    @property
    def ready(self):
        return self.count >= self.min_samples

    @property
    def pose(self):
        x, y, c, s = self.mean
        return {'x': float(x), 'y': float(y), 'yaw': atan2(s, c)}

    def add(self, tag, distance):
        """Tra ve False neu so do bi loai vi lech qua xa so voi trung binh."""
        if self.ready:
            now = self.pose
            if (hypot(tag['x'] - now['x'], tag['y'] - now['y']) > self.gate_xy
                    or abs(wrap(tag['yaw'] - now['yaw'])) > self.gate_yaw):
                self.rejected += 1
                if self.rejected <= 10:
                    return False
                self.reset()                # sai lien tuc: trung binh cu moi la cai sai, do lai tu so nay
        self.rejected = 0
        w = 1.0 / max(distance, 0.1) ** 4
        self.weight = self.forget * self.weight + w
        sample = np.array([tag['x'], tag['y'], cos(tag['yaw']), sin(tag['yaw'])])
        self.mean = self.mean + w / self.weight * (sample - self.mean)
        self.count += 1
        return True
