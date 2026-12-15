"""Fast NumPy OccupancyGrid -> QImage converter with incremental update support."""
from dataclasses import dataclass
from typing import Optional

import numpy as np
from PyQt6.QtGui import QImage


def _build_map_lut() -> np.ndarray:
    """Build 256x4 RGBA LUT matching RViz2 'map' color scheme (indexed by uint8(int8))."""
    lut = np.zeros((256, 4), dtype=np.uint8)
    # 0..100: free (light) -> occupied (dark)
    for v in range(0, 101):
        shade = int(round(255 * (100 - v) / 100.0))
        lut[v] = (shade, shade, shade, 255)
    # 101..127: out-of-range positive values (soft green-gray)
    lut[101:128] = (120, 140, 120, 255)
    # 128..254: negative values other than -1
    lut[128:255] = (140, 155, 165, 180)
    # 255 == uint8(-1): unknown space
    lut[255] = (165, 178, 192, 210)
    return lut


def _build_costmap_lut(alpha_scale: float = 0.55) -> np.ndarray:
    """Build 256x4 RGBA LUT matching RViz2 Nav2 'costmap' color scheme."""
    lut = np.zeros((256, 4), dtype=np.uint8)
    a = int(round(255 * alpha_scale))
    # 0: free space -> fully transparent
    lut[0] = (0, 0, 0, 0)
    # 1..98: blue -> red/magenta gradient
    for v in range(1, 99):
        t = (v - 1) / 97.0
        r = int(round(255 * t))
        g = int(round(40 * (1.0 - t)))
        b = int(round(255 * (1.0 - t)))
        lut[v] = (r, g, b, a)
    # 99: inscribed inflated obstacle -> cyan
    lut[99] = (0, 220, 255, min(255, a + 45))
    # 100: lethal obstacle -> vivid magenta/purple
    lut[100] = (230, 0, 200, min(255, a + 70))
    # 255 == uint8(-1): unknown -> transparent in costmap overlay
    lut[255] = (0, 0, 0, 0)
    return lut


MAP_LUT = _build_map_lut()
GLOBAL_COSTMAP_LUT = _build_costmap_lut(alpha_scale=0.35)
LOCAL_COSTMAP_LUT = _build_costmap_lut(alpha_scale=0.52)


@dataclass
class GridLayerData:
    """Cached occupancy grid + RGBA QImage for zero-allocation repaints."""

    width: int
    height: int
    resolution: float
    origin_x: float
    origin_y: float
    origin_yaw: float
    frame_id: str
    raw: np.ndarray  # shape (height, width), dtype uint8
    rgba: np.ndarray  # shape (height, width, 4), dtype uint8
    image: QImage

    @classmethod
    def from_array(
        cls,
        data: np.ndarray,
        width: int,
        height: int,
        resolution: float,
        origin_x: float,
        origin_y: float,
        origin_yaw: float,
        frame_id: str,
        lut: np.ndarray,
    ) -> "GridLayerData":
        raw = np.asarray(data, dtype=np.int8).view(np.uint8).reshape((height, width)).copy()
        rgba = np.ascontiguousarray(lut[raw])
        image = QImage(
            rgba.data, width, height, width * 4, QImage.Format.Format_RGBA8888
        ).copy()
        return cls(
            width=width,
            height=height,
            resolution=resolution,
            origin_x=origin_x,
            origin_y=origin_y,
            origin_yaw=origin_yaw,
            frame_id=frame_id,
            raw=raw,
            rgba=rgba,
            image=image,
        )

    def apply_patch(
        self,
        x: int,
        y: int,
        patch_w: int,
        patch_h: int,
        patch_data: np.ndarray,
        lut: np.ndarray,
    ) -> bool:
        """Apply an OccupancyGridUpdate patch in-place and refresh cached QImage."""
        if patch_w <= 0 or patch_h <= 0:
            return False
        x0 = max(0, x)
        y0 = max(0, y)
        x1 = min(self.width, x + patch_w)
        y1 = min(self.height, y + patch_h)
        if x1 <= x0 or y1 <= y0:
            return False
        patch = np.asarray(patch_data, dtype=np.int8).view(np.uint8).reshape((patch_h, patch_w))
        sub = patch[(y0 - y):(y1 - y), (x0 - x):(x1 - x)]
        self.raw[y0:y1, x0:x1] = sub
        self.rgba[y0:y1, x0:x1] = lut[sub]
        self.image = QImage(
            self.rgba.data, self.width, self.height, self.width * 4, QImage.Format.Format_RGBA8888
        ).copy()
        return True

    def world_bounds(self) -> Optional[tuple]:
        """Return (min_x, min_y, max_x, max_y) in the grid's frame."""
        if self.width <= 0 or self.height <= 0 or self.resolution <= 0:
            return None
        w_m = self.width * self.resolution
        h_m = self.height * self.resolution
        c = float(np.cos(self.origin_yaw))
        s = float(np.sin(self.origin_yaw))
        corners = [
            (self.origin_x, self.origin_y),
            (self.origin_x + c * w_m, self.origin_y + s * w_m),
            (self.origin_x - s * h_m, self.origin_y + c * h_m),
            (self.origin_x + c * w_m - s * h_m, self.origin_y + s * w_m + c * h_m),
        ]
        xs = [p[0] for p in corners]
        ys = [p[1] for p in corners]
        return (min(xs), min(ys), max(xs), max(ys))
