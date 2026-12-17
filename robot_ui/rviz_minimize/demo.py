"""Offline synthetic Nav2 demo feeder for testing UI, rendering, and touch gestures without ROS."""
import math
from typing import Optional, Tuple

import numpy as np
from PyQt6.QtCore import QObject, QTimer, pyqtSignal

from .occupancy import GLOBAL_COSTMAP_LUT, LOCAL_COSTMAP_LUT, MAP_LUT, GridLayerData


class DemoBridge(QObject):
    """Generates a realistic indoor map, costmaps, animated robot, LiDAR scan, and path."""

    map_updated = pyqtSignal(object)
    global_costmap_updated = pyqtSignal(object)
    local_costmap_updated = pyqtSignal(object)
    plan_updated = pyqtSignal(object)
    footprint_updated = pyqtSignal(str, object)
    scan_updated = pyqtSignal(str, object)
    robot_pose_updated = pyqtSignal(object)
    nav_status_changed = pyqtSignal(str, bool)
    log_message = pyqtSignal(str)

    def __init__(self, parent: Optional[QObject] = None) -> None:
        super().__init__(parent)
        self._t: float = 0.0
        self._pose: Tuple[float, float, float] = (0.0, 0.0, 0.25)
        self._goal: Optional[Tuple[float, float, float]] = (3.5, 2.0, 0.0)
        self._timer = QTimer(self)
        self._timer.timeout.connect(self._tick)

    def start(self) -> None:
        self._emit_static_layers()
        self.nav_status_changed.emit("Chế độ Demo (không cần ROS)", False)
        self._tick()
        self._timer.start(80)

    def _emit_static_layers(self) -> None:
        w, h, res = 240, 180, 0.05  # 12m x 9m room
        ox, oy = -6.0, -4.5
        grid = np.full((h, w), -1, dtype=np.int8)
        # Interior free space
        grid[15:165, 15:225] = 0
        # Outer walls
        grid[15:18, 15:225] = 100
        grid[162:165, 15:225] = 100
        grid[15:165, 15:18] = 100
        grid[15:165, 222:225] = 100
        # Interior obstacle pillars / hallway divider
        grid[60:110, 95:105] = 100
        grid[115:135, 155:180] = 100
        grid[35:55, 150:175] = 100

        static_map = GridLayerData.from_array(grid, w, h, res, ox, oy, 0.0, "map", MAP_LUT)
        self.map_updated.emit(static_map)

        # Simple inflated global costmap around obstacles
        cost = np.zeros((h, w), dtype=np.int8)
        obs = grid == 100
        cost[obs] = 100
        for dy in range(-4, 5):
            for dx in range(-4, 5):
                dist = math.hypot(dx, dy)
                if 0 < dist <= 4.5:
                    val = int(max(10, 99 - dist * 20))
                    shifted = np.roll(np.roll(obs, dy, axis=0), dx, axis=1)
                    cost = np.where(shifted & (cost < val), val, cost).astype(np.int8)
        global_cm = GridLayerData.from_array(cost, w, h, res, ox, oy, 0.0, "map", GLOBAL_COSTMAP_LUT)
        self.global_costmap_updated.emit(global_cm)

    def _tick(self) -> None:
        self._t += 0.08
        rx, ry, ryaw = self._pose
        if self._goal is not None:
            gx, gy, gyaw = self._goal
            dx, dy = gx - rx, gy - ry
            dist = math.hypot(dx, dy)
            if dist > 0.08:
                target_yaw = math.atan2(dy, dx)
                ryaw = target_yaw
                step = min(dist, 0.035)
                rx += math.cos(ryaw) * step
                ry += math.sin(ryaw) * step
                self._pose = (rx, ry, ryaw)
                # Curved demo path from robot to goal
                ts = np.linspace(0.0, 1.0, 30)
                plan = np.column_stack([
                    rx + (gx - rx) * ts,
                    ry + (gy - ry) * ts + 0.25 * np.sin(ts * math.pi),
                ])
                self.plan_updated.emit(plan)
            else:
                self._pose = (gx, gy, gyaw)
                self._goal = None
                self.plan_updated.emit(None)
                self.nav_status_changed.emit("Demo: Đã đến đích", False)

        self.robot_pose_updated.emit(self._pose)

        # Local footprint around robot
        c, s = math.cos(ryaw), math.sin(ryaw)
        local_poly = np.array([
            [0.28, 0.22], [-0.28, 0.22], [-0.28, -0.22], [0.28, -0.22]
        ], dtype=np.float64)
        rot = np.array([[c, -s], [s, c]])
        fp = (local_poly @ rot.T) + np.array([rx, ry])
        self.footprint_updated.emit("local", fp)

        # Synthetic 360-deg LiDAR ring
        angles = np.linspace(-math.pi, math.pi, 180, endpoint=False)
        radii = 2.8 + 0.35 * np.sin(3.0 * angles + self._t * 0.5)
        scan = np.column_stack([
            rx + radii * np.cos(angles + ryaw),
            ry + radii * np.sin(angles + ryaw),
        ])
        self.scan_updated.emit("merged_scan", scan)

        # Small local costmap centered on robot
        lw, lh, lres = 60, 60, 0.05
        lgrid = np.zeros((lh, lw), dtype=np.int8)
        yy, xx = np.ogrid[:lh, :lw]
        ring = np.hypot(xx - 48, yy - 30)
        lgrid[ring < 7] = 55
        lgrid[ring < 4] = 99
        lgrid[ring < 2.2] = 100
        local_cm = GridLayerData.from_array(
            lgrid, lw, lh, lres, rx - 1.5, ry - 1.5, 0.0, "map", LOCAL_COSTMAP_LUT
        )
        self.local_costmap_updated.emit(local_cm)

    def publish_initial_pose(self, x: float, y: float, yaw: float) -> None:
        self._pose = (x, y, yaw)
        self.robot_pose_updated.emit(self._pose)
        self.log_message.emit(f"[Demo] Đặt 2D Pose Estimate: ({x:.2f}, {y:.2f}, {math.degrees(yaw):.0f}°)")

    def send_nav_goal(self, x: float, y: float, yaw: float) -> None:
        self._goal = (x, y, yaw)
        self.nav_status_changed.emit("Demo: Đang điều hướng...", True)
        self.log_message.emit(f"[Demo] Gửi Nav2 Goal: ({x:.2f}, {y:.2f}, {math.degrees(yaw):.0f}°)")

    def cancel_nav_goal(self) -> None:
        self._goal = None
        self.plan_updated.emit(None)
        self.nav_status_changed.emit("Demo: Đã hủy mục tiêu", False)

    def shutdown(self) -> None:
        self._timer.stop()
