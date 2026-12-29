"""Bien anh do sau cua camera thanh mot lidar nhin thap: thay mui giay, hop thap ma tia lidar bay qua dau.

Khong phu thuoc ROS de test rieng duoc. Don vi m. Anh do sau: 0 = camera khong do duoc cho do.
"""
from collections import deque

import numpy as np


def to_metres(data, width, height, step, encoding):
    """Anh trong tin nhan ROS -> mang (height, width) tinh bang m."""
    if encoding == '16UC1':                                     # RealSense: so nguyen, mm
        return np.frombuffer(data, np.uint16).reshape(height, step // 2)[:, :width] * np.float32(0.001)
    depth = np.frombuffer(data, np.float32).reshape(height, step // 4)[:, :width]     # Gazebo: m
    return np.where(np.isfinite(depth), depth, 0.0).astype(np.float32)


def scaled(info, image):
    """Ma tran K 3x3 cho dung co anh dang nhan: driver gop 2x2 ma camera_info van ghi co cu thi doi theo."""
    return np.array(info.k).reshape(3, 3) * [[image.width / info.width], [image.height / info.height], [1.0]]


class DepthScan:
    """Moi dai doc hep cua anh cho mot diem: cho GAN NHAT nho len khoi mat san trong dai do."""

    STRIP = 2           # so cot anh trong mot dai
    SUPPORT = 5         # phai co it nhat chung nay pixel cung thay thi moi tin

    def __init__(self, k, camera, floor, clear, slope):
        """k: ma tran 3x3 cua anh. camera: ma tran 4x4 camera -> base_link. floor: san thap hon base_link (m).

        Coi la vat khi cao hon san qua clear + slope * khoang cach. Phan slope de bu camera gan hoi chuc.
        """
        self.k, self.camera, self.floor, self.clear, self.slope = k, camera, floor, clear, slope
        self.frames, self.shape = deque(maxlen=3), None

    def aim(self, height, width):
        """Huong nhin cua tung pixel trong base_link, xep san theo dai."""
        v, u = np.mgrid[0:height, 0:width - width % self.STRIP]
        rays = np.stack(((u - self.k[0, 2]) / self.k[0, 0], (v - self.k[1, 2]) / self.k[1, 1],
                         np.ones(u.shape)), axis=-1) @ self.camera[:3, :3].T
        self.rays = np.stack([self.strips(rays[..., i]) for i in range(3)]).astype(np.float32)
        self.flat = np.hypot(self.rays[0], self.rays[1])
        self.shape = height, width

    def strips(self, image):
        """(so dai, so pixel moi dai)."""
        width = image.shape[1] - image.shape[1] % self.STRIP
        return image[:, :width].T.reshape(width // self.STRIP, -1)

    def add(self, depth):
        """Nhan mot anh (m). Tra ve (diem vat can trong base_link, ti le pixel khong do duoc).

        None khi chua du ba anh. Lay trung vi ba anh: nhieu chi hien trong mot anh thi bi bo.
        """
        if self.shape != depth.shape:
            self.frames.clear()
            self.aim(*depth.shape)
        self.frames.append(self.strips(depth))
        if len(self.frames) < 3:
            return None
        a, b, c = self.frames
        steady = np.maximum(np.minimum(a, b), np.minimum(np.maximum(a, b), c))
        away = steady * self.flat                                       # xa bao nhieu tren mat san
        height = steady * self.rays[2] + self.camera[2, 3] + self.floor
        seen = steady > 0
        self.latest = steady, height, seen
        away[~seen | (height < self.clear + self.slope * away)] = np.inf
        pick = np.argpartition(away, self.SUPPORT - 1, axis=1)[:, self.SUPPORT - 1]
        row = np.arange(len(pick))
        ok = np.isfinite(away[row, pick])
        points = (steady[row, pick] * self.rays[:2, row, pick])[:, ok].T + self.camera[:2, 3]
        return points, 1.0 - float(seen.mean())

    def floor_tilt(self):
        """(do cao san doc duoc ngay duoi camera (m), goc chuc, goc nghieng (rad)). None neu thay qua it san.

        Khai bao camera dung thi ca ba bang 0. Goc chuc duong: san cang ra xa doc ra cang cao, tuc la camera dang
        chuc xuong hon khai bao. Goc nghieng duong: san ben trai xe doc ra cao hon ben phai.
        """
        depth, height, seen = self.latest
        back, left = -depth * self.rays[0], depth * self.rays[1]
        tall = back[seen & (height > 0.10)]                 # tuong, hop: chi lay san nam truoc chung
        end = min(0.9, np.percentile(tall, 2) - 0.08) if tall.size else 0.9
        near = seen & (back < end) & (np.abs(height) < 0.02 + 0.08 * back)
        if near.sum() < 200:
            return None
        plane = np.column_stack((np.ones(near.sum()), back[near], left[near]))
        start, down, side = np.linalg.lstsq(plane, height[near], rcond=None)[0]
        return float(start), float(np.arctan(down)), float(np.arctan(side))
