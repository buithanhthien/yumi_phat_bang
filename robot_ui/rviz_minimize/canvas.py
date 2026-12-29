"""Pure-2D PyQt6 QPainter map canvas with multi-touch (pan, pinch-zoom, rotate) and Nav2 tools."""
from enum import Enum
import math
import time
from typing import Dict, List, Optional, Tuple

import numpy as np
from PyQt6.QtCore import QEvent, QPointF, QRectF, Qt, pyqtSignal
from PyQt6.QtGui import (
    QBrush,
    QColor,
    QEventPoint,
    QFont,
    QPainter,
    QPainterPath,
    QPen,
    QPolygonF,
    QTransform,
)
from PyQt6.QtWidgets import QWidget

from .config import RvizConfig
from .occupancy import GridLayerData


class ToolMode(str, Enum):
    VIEW = "view"
    POSE_ESTIMATE = "pose_estimate"
    NAV_GOAL = "nav_goal"
    MEASURE = "measure"


def _normalize_angle(angle: float) -> float:
    while angle > math.pi:
        angle -= 2.0 * math.pi
    while angle < -math.pi:
        angle += 2.0 * math.pi
    return angle


class MapCanvas(QWidget):
    """Lightweight 2D Nav2 visualization canvas supporting multi-touch and mouse input."""

    pose_estimate_requested = pyqtSignal(float, float, float)  # x, y, yaw
    nav_goal_requested = pyqtSignal(float, float, float)       # x, y, yaw
    measurement_changed = pyqtSignal(float, float, float, float)  # dist, dx, dy, angle_deg
    mode_changed = pyqtSignal(str)
    view_changed = pyqtSignal(float, float)  # scale_px_per_m, rotation_deg

    MIN_SCALE = 8.0
    MAX_SCALE = 500.0

    def __init__(self, config: RvizConfig, parent: Optional[QWidget] = None) -> None:
        super().__init__(parent)
        self._config = config
        self.setAttribute(Qt.WidgetAttribute.WA_AcceptTouchEvents, True)
        self.setAttribute(Qt.WidgetAttribute.WA_OpaquePaintEvent, True)
        self.setFocusPolicy(Qt.FocusPolicy.StrongFocus)
        self.setMouseTracking(True)
        self.setMinimumSize(320, 240)

        # Camera state (world coordinates in map frame)
        self.center_x: float = 0.0
        self.center_y: float = 0.0
        self.scale: float = 65.0  # pixels per meter
        self.rotation: float = 0.0  # radians CCW
        self.follow_robot: bool = False
        self._has_fitted_map: bool = False

        # Layer visibility
        self._layers: Dict[str, bool] = dict(config.default_layers)

        # Data buffers (all in map_frame)
        self._map_grid: Optional[GridLayerData] = None
        self._global_costmap: Optional[GridLayerData] = None
        self._local_costmap: Optional[GridLayerData] = None
        self._plan_points: Optional[np.ndarray] = None  # shape (N, 2)
        self._global_footprint: Optional[np.ndarray] = None  # shape (N, 2)
        self._local_footprint: Optional[np.ndarray] = None   # shape (N, 2)
        self._scans: Dict[str, Optional[np.ndarray]] = {
            "merged_scan": None,
            "front_scan": None,
            "rear_scan": None,
        }
        self._robot_pose: Optional[Tuple[float, float, float]] = None  # (x, y, yaw)
        self._active_goal: Optional[Tuple[float, float, float]] = None  # (x, y, yaw)
        self._predock: Optional[Tuple[float, float, float]] = None  # (x, y, yaw), tab Docking

        # Tool / gesture state
        self._mode: ToolMode = ToolMode.VIEW
        self._drag_start_world: Optional[Tuple[float, float]] = None
        self._drag_curr_world: Optional[Tuple[float, float]] = None
        self._measure_points: Optional[Tuple[Tuple[float, float], Tuple[float, float]]] = None

        # Mouse state
        self._mouse_pan_last: Optional[QPointF] = None
        self._mouse_rot_last: Optional[QPointF] = None

        # Multi-touch state
        self._touch_active: bool = False
        self._last_touch_time: float = 0.0
        self._touch_count: int = 0
        self._touch_single_last: Optional[QPointF] = None
        self._touch_two_last: Optional[Tuple[QPointF, QPointF]] = None

        self._dirty: bool = True

    # ------------------------------------------------------------------
    # Public data setters
    # ------------------------------------------------------------------
    def set_layer_visible(self, name: str, visible: bool) -> None:
        self._layers[name] = bool(visible)
        self.mark_dirty()

    def is_layer_visible(self, name: str) -> bool:
        return self._layers.get(name, False)

    def set_mode(self, mode: ToolMode) -> None:
        if self._mode != mode:
            self._mode = mode
            self._drag_start_world = None
            self._drag_curr_world = None
            if mode != ToolMode.MEASURE:
                self._measure_points = None
            self.mode_changed.emit(mode.value)
            self.mark_dirty()

    @property
    def mode(self) -> ToolMode:
        return self._mode

    def set_follow_robot(self, enabled: bool) -> None:
        self.follow_robot = bool(enabled)
        if self.follow_robot and self._robot_pose is not None:
            self.center_x, self.center_y = self._robot_pose[0], self._robot_pose[1]
        self.mark_dirty()

    def set_map_grid(self, grid: Optional[GridLayerData]) -> None:
        self._map_grid = grid
        if grid is not None and not self._has_fitted_map:
            self._has_fitted_map = True
            self.fit_map()
        self.mark_dirty()

    def set_global_costmap(self, grid: Optional[GridLayerData]) -> None:
        self._global_costmap = grid
        self.mark_dirty()

    def set_local_costmap(self, grid: Optional[GridLayerData]) -> None:
        self._local_costmap = grid
        self.mark_dirty()

    def set_plan(self, points: Optional[np.ndarray]) -> None:
        self._plan_points = points
        self.mark_dirty()

    def set_footprint(self, kind: str, points: Optional[np.ndarray]) -> None:
        if kind == "global":
            self._global_footprint = points
        else:
            self._local_footprint = points
        self.mark_dirty()

    def set_scan(self, key: str, points: Optional[np.ndarray]) -> None:
        if key in self._scans:
            self._scans[key] = points
            self.mark_dirty()

    def set_robot_pose(self, pose: Optional[Tuple[float, float, float]]) -> None:
        self._robot_pose = pose
        if self.follow_robot and pose is not None:
            self.center_x, self.center_y = pose[0], pose[1]
        self.mark_dirty()

    def set_active_goal(self, goal: Optional[Tuple[float, float, float]]) -> None:
        self._active_goal = goal
        self.mark_dirty()

    def set_predock(self, pose: Optional[Tuple[float, float, float]]) -> None:
        self._predock = pose
        self.mark_dirty()

    def clear_measurement(self) -> None:
        self._measure_points = None
        self.mark_dirty()

    def mark_dirty(self) -> None:
        self._dirty = True

    def flush_repaint(self) -> None:
        """Called by a throttled timer (e.g. 25 FPS) to repaint only when needed."""
        if self._dirty:
            self._dirty = False
            self.update()

    # ------------------------------------------------------------------
    # Camera helpers
    # ------------------------------------------------------------------
    def _world_transform(self) -> QTransform:
        t = QTransform()
        t.translate(self.width() * 0.5, self.height() * 0.5)
        t.scale(self.scale, -self.scale)
        t.rotateRadians(self.rotation)
        t.translate(-self.center_x, -self.center_y)
        return t

    def world_to_screen(self, wx: float, wy: float) -> QPointF:
        dx = wx - self.center_x
        dy = wy - self.center_y
        c = math.cos(self.rotation)
        s = math.sin(self.rotation)
        rx = c * dx - s * dy
        ry = s * dx + c * dy
        sx = self.width() * 0.5 + rx * self.scale
        sy = self.height() * 0.5 - ry * self.scale
        return QPointF(sx, sy)

    def screen_to_world(self, sx: float, sy: float) -> Tuple[float, float]:
        rx = (sx - self.width() * 0.5) / self.scale
        ry = -(sy - self.height() * 0.5) / self.scale
        c = math.cos(-self.rotation)
        s = math.sin(-self.rotation)
        wx = self.center_x + c * rx - s * ry
        wy = self.center_y + s * rx + c * ry
        return (wx, wy)

    def zoom_by(self, factor: float, anchor_screen: Optional[QPointF] = None) -> None:
        if anchor_screen is None:
            anchor_screen = QPointF(self.width() * 0.5, self.height() * 0.5)
        wx, wy = self.screen_to_world(anchor_screen.x(), anchor_screen.y())
        new_scale = max(self.MIN_SCALE, min(self.MAX_SCALE, self.scale * factor))
        if abs(new_scale - self.scale) < 1e-6:
            return
        self.scale = new_scale
        # Keep anchor_world fixed at anchor_screen
        nx, ny = self.screen_to_world(anchor_screen.x(), anchor_screen.y())
        self.center_x += wx - nx
        self.center_y += wy - ny
        self._emit_view_changed()
        self.mark_dirty()

    def rotate_by(self, delta_rad: float, anchor_screen: Optional[QPointF] = None) -> None:
        if anchor_screen is None:
            anchor_screen = QPointF(self.width() * 0.5, self.height() * 0.5)
        wx, wy = self.screen_to_world(anchor_screen.x(), anchor_screen.y())
        self.rotation = _normalize_angle(self.rotation + delta_rad)
        nx, ny = self.screen_to_world(anchor_screen.x(), anchor_screen.y())
        self.center_x += wx - nx
        self.center_y += wy - ny
        self._emit_view_changed()
        self.mark_dirty()

    def reset_rotation(self) -> None:
        self.rotation = 0.0
        self._emit_view_changed()
        self.mark_dirty()

    def fit_map(self) -> None:
        grid = self._map_grid or self._global_costmap
        if grid is None:
            if self._robot_pose is not None:
                self.center_x, self.center_y = self._robot_pose[0], self._robot_pose[1]
            else:
                self.center_x, self.center_y = 0.0, 0.0
            self.scale = 65.0
            self.rotation = 0.0
            self._emit_view_changed()
            self.mark_dirty()
            return
        bounds = grid.world_bounds()
        if bounds is None:
            return
        min_x, min_y, max_x, max_y = bounds
        w_m = max(1.0, max_x - min_x)
        h_m = max(1.0, max_y - min_y)
        self.center_x = 0.5 * (min_x + max_x)
        self.center_y = 0.5 * (min_y + max_y)
        self.rotation = 0.0
        avail_w = max(100.0, self.width() * 0.9)
        avail_h = max(100.0, self.height() * 0.9)
        self.scale = max(self.MIN_SCALE, min(self.MAX_SCALE, min(avail_w / w_m, avail_h / h_m)))
        self._emit_view_changed()
        self.mark_dirty()

    def center_on_robot(self) -> None:
        if self._robot_pose is not None:
            self.center_x, self.center_y = self._robot_pose[0], self._robot_pose[1]
            self.mark_dirty()

    def _emit_view_changed(self) -> None:
        self.view_changed.emit(self.scale, math.degrees(self.rotation))

    # ------------------------------------------------------------------
    # Multi-touch & Mouse events
    # ------------------------------------------------------------------
    def _apply_two_finger_gesture(
        self, p0_prev: QPointF, p1_prev: QPointF, p0_curr: QPointF, p1_curr: QPointF
    ) -> None:
        """Simultaneous pinch-to-zoom, twist-to-rotate, and midpoint pan."""
        mid_prev = QPointF(0.5 * (p0_prev.x() + p1_prev.x()), 0.5 * (p0_prev.y() + p1_prev.y()))
        mid_curr = QPointF(0.5 * (p0_curr.x() + p1_curr.x()), 0.5 * (p0_curr.y() + p1_curr.y()))

        v_prev_x = p1_prev.x() - p0_prev.x()
        v_prev_y = p1_prev.y() - p0_prev.y()
        v_curr_x = p1_curr.x() - p0_curr.x()
        v_curr_y = p1_curr.y() - p0_curr.y()

        dist_prev = math.hypot(v_prev_x, v_prev_y)
        dist_curr = math.hypot(v_curr_x, v_curr_y)

        # Anchor world point under previous midpoint
        anchor_wx, anchor_wy = self.screen_to_world(mid_prev.x(), mid_prev.y())

        if dist_prev > 12.0 and dist_curr > 12.0:
            factor = dist_curr / dist_prev
            self.scale = max(self.MIN_SCALE, min(self.MAX_SCALE, self.scale * factor))
            # Screen Y is downward, so positive screen-angle delta corresponds to clockwise
            # rotation; negating gives CCW world rotation matching fingers naturally.
            ang_prev = math.atan2(v_prev_y, v_prev_x)
            ang_curr = math.atan2(v_curr_y, v_curr_x)
            delta_ang = _normalize_angle(ang_curr - ang_prev)
            self.rotation = _normalize_angle(self.rotation - delta_ang)

        # Shift center so anchor_world now sits directly under mid_curr
        new_wx, new_wy = self.screen_to_world(mid_curr.x(), mid_curr.y())
        self.center_x += anchor_wx - new_wx
        self.center_y += anchor_wy - new_wy
        self.follow_robot = False
        self._emit_view_changed()
        self.mark_dirty()

    def _pan_by_screen_points(self, prev: QPointF, curr: QPointF) -> None:
        w_prev = self.screen_to_world(prev.x(), prev.y())
        w_curr = self.screen_to_world(curr.x(), curr.y())
        self.center_x += w_prev[0] - w_curr[0]
        self.center_y += w_prev[1] - w_curr[1]
        self.follow_robot = False
        self.mark_dirty()

    def _finish_tool_drag(self) -> None:
        if self._drag_start_world is None or self._drag_curr_world is None:
            self._drag_start_world = None
            self._drag_curr_world = None
            return
        x0, y0 = self._drag_start_world
        x1, y1 = self._drag_curr_world
        dx, dy = x1 - x0, y1 - y0
        dist = math.hypot(dx, dy)
        yaw = math.atan2(dy, dx) if dist > 1e-3 else 0.0

        if self._mode == ToolMode.POSE_ESTIMATE:
            self.pose_estimate_requested.emit(x0, y0, yaw)
            self._drag_start_world = None
            self._drag_curr_world = None
            self.set_mode(ToolMode.VIEW)
        elif self._mode == ToolMode.NAV_GOAL:
            self._active_goal = (x0, y0, yaw)
            self.nav_goal_requested.emit(x0, y0, yaw)
            self._drag_start_world = None
            self._drag_curr_world = None
            self.set_mode(ToolMode.VIEW)
        elif self._mode == ToolMode.MEASURE:
            self._measure_points = ((x0, y0), (x1, y1))
            self.measurement_changed.emit(dist, dx, dy, math.degrees(yaw))
            self._drag_start_world = None
            self._drag_curr_world = None
            self.mark_dirty()

    def event(self, ev) -> bool:
        etype = ev.type()
        if etype in (
            QEvent.Type.TouchBegin,
            QEvent.Type.TouchUpdate,
            QEvent.Type.TouchEnd,
            QEvent.Type.TouchCancel,
        ):
            self._handle_touch(ev)
            ev.accept()
            return True
        return super().event(ev)

    def _handle_touch(self, ev) -> None:
        etype = ev.type()
        self._last_touch_time = time.monotonic()

        if etype in (QEvent.Type.TouchEnd, QEvent.Type.TouchCancel):
            if self._touch_count == 1 and self._mode != ToolMode.VIEW:
                self._finish_tool_drag()
            self._touch_active = False
            self._touch_count = 0
            self._touch_single_last = None
            self._touch_two_last = None
            return

        points = [
            pt.position()
            for pt in ev.points()
            if pt.state() != QEventPoint.State.Released
        ]
        count = len(points)
        if count == 0:
            if self._touch_count == 1 and self._mode != ToolMode.VIEW:
                self._finish_tool_drag()
            self._touch_active = False
            self._touch_count = 0
            self._touch_single_last = None
            self._touch_two_last = None
            return

        self._touch_active = True

        if count >= 2:
            p0, p1 = points[0], points[1]
            # Switching from 1 finger to 2 fingers cancels any in-progress tool drag
            if self._touch_count != 2:
                self._drag_start_world = None
                self._drag_curr_world = None
                self._touch_two_last = (p0, p1)
                self._touch_single_last = None
                self._touch_count = 2
                return
            if self._touch_two_last is not None:
                self._apply_two_finger_gesture(
                    self._touch_two_last[0], self._touch_two_last[1], p0, p1
                )
            self._touch_two_last = (p0, p1)
            return

        # Exactly 1 finger
        p0 = points[0]
        if self._touch_count != 1:
            # Fresh 1-finger touch (or just released 2nd finger): reset anchor without jumping
            self._touch_count = 1
            self._touch_two_last = None
            self._touch_single_last = p0
            if etype == QEvent.Type.TouchBegin and self._mode != ToolMode.VIEW:
                w = self.screen_to_world(p0.x(), p0.y())
                self._drag_start_world = w
                self._drag_curr_world = w
                self.mark_dirty()
            return

        if self._mode == ToolMode.VIEW:
            if self._touch_single_last is not None:
                self._pan_by_screen_points(self._touch_single_last, p0)
        elif self._drag_start_world is not None:
            self._drag_curr_world = self.screen_to_world(p0.x(), p0.y())
            if self._mode == ToolMode.MEASURE:
                x0, y0 = self._drag_start_world
                x1, y1 = self._drag_curr_world
                self.measurement_changed.emit(
                    math.hypot(x1 - x0, y1 - y0), x1 - x0, y1 - y0,
                    math.degrees(math.atan2(y1 - y0, x1 - x0)),
                )
            self.mark_dirty()
        self._touch_single_last = p0

    def _ignore_synthesized_mouse(self, ev=None) -> bool:
        elapsed = time.monotonic() - self._last_touch_time
        return elapsed < 0.25 or (self._touch_active and elapsed < 2.0)

    def hideEvent(self, ev) -> None:
        self._touch_active = False
        self._touch_count = 0
        self._touch_single_last = None
        self._touch_two_last = None
        self._mouse_pan_last = None
        self._mouse_rot_last = None
        super().hideEvent(ev)

    def mousePressEvent(self, ev) -> None:
        if self._ignore_synthesized_mouse(ev):
            return
        pos = ev.position()
        if ev.button() == Qt.MouseButton.RightButton or (
            ev.button() == Qt.MouseButton.LeftButton
            and bool(ev.modifiers() & Qt.KeyboardModifier.ShiftModifier)
        ):
            self._mouse_rot_last = pos
            return
        if ev.button() == Qt.MouseButton.LeftButton:
            if self._mode == ToolMode.VIEW:
                self._mouse_pan_last = pos
            else:
                w = self.screen_to_world(pos.x(), pos.y())
                self._drag_start_world = w
                self._drag_curr_world = w
                self.mark_dirty()

    def mouseMoveEvent(self, ev) -> None:
        if self._ignore_synthesized_mouse(ev):
            return
        pos = ev.position()
        if self._mouse_rot_last is not None:
            dx = pos.x() - self._mouse_rot_last.x()
            self.rotate_by(-dx * 0.006)
            self._mouse_rot_last = pos
            return
        if self._mouse_pan_last is not None:
            self._pan_by_screen_points(self._mouse_pan_last, pos)
            self._mouse_pan_last = pos
            return
        if self._drag_start_world is not None:
            self._drag_curr_world = self.screen_to_world(pos.x(), pos.y())
            if self._mode == ToolMode.MEASURE:
                x0, y0 = self._drag_start_world
                x1, y1 = self._drag_curr_world
                self.measurement_changed.emit(
                    math.hypot(x1 - x0, y1 - y0), x1 - x0, y1 - y0,
                    math.degrees(math.atan2(y1 - y0, x1 - x0)),
                )
            self.mark_dirty()

    def mouseReleaseEvent(self, ev) -> None:
        if self._ignore_synthesized_mouse(ev):
            return
        if self._mouse_rot_last is not None:
            self._mouse_rot_last = None
        if self._mouse_pan_last is not None:
            self._mouse_pan_last = None
        if self._drag_start_world is not None:
            self._drag_curr_world = self.screen_to_world(ev.position().x(), ev.position().y())
            self._finish_tool_drag()

    def wheelEvent(self, ev) -> None:
        delta = ev.angleDelta().y()
        if delta == 0:
            delta = ev.pixelDelta().y()
        if delta == 0:
            return
        factor = 1.15 if delta > 0 else (1.0 / 1.15)
        self.zoom_by(factor, ev.position())
        ev.accept()

    # ------------------------------------------------------------------
    # Painting
    # ------------------------------------------------------------------
    def paintEvent(self, ev) -> None:
        painter = QPainter(self)
        painter.setRenderHint(QPainter.RenderHint.Antialiasing, True)
        painter.fillRect(self.rect(), QColor(34, 39, 49))

        world_tf = self._world_transform()

        # 1. Grid
        if self._layers.get("grid", True):
            self._draw_grid(painter)

        # 2. Occupancy grids (Map, Global Costmap, Local Costmap)
        painter.save()
        painter.setTransform(world_tf)
        if self._layers.get("map", True) and self._map_grid is not None:
            self._draw_occupancy(painter, self._map_grid)
        if self._layers.get("global_costmap", True) and self._global_costmap is not None:
            self._draw_occupancy(painter, self._global_costmap)
        if self._layers.get("local_costmap", True) and self._local_costmap is not None:
            self._draw_occupancy(painter, self._local_costmap)
        painter.restore()

        # 3. Global path (/plan)
        if self._layers.get("plan", True) and self._plan_points is not None:
            self._draw_path(painter, self._plan_points)

        # 4. Footprints
        if self._layers.get("footprint", True):
            if self._global_footprint is not None:
                self._draw_polygon(painter, self._global_footprint, QColor(255, 64, 200), 2.0)
            if self._local_footprint is not None:
                self._draw_polygon(painter, self._local_footprint, QColor(0, 235, 255), 2.2)

        # 5. LiDAR scans
        scan_styles = (
            ("merged_scan", QColor(255, 70, 70), 3.0),
            ("front_scan", QColor(0, 225, 130), 2.6),
            ("rear_scan", QColor(70, 155, 255), 2.6),
        )
        for key, color, size in scan_styles:
            if self._layers.get(key, False) and self._scans.get(key) is not None:
                self._draw_scan(painter, self._scans[key], color, size)

        # 6. Active Nav2 goal arrow
        if self._active_goal is not None:
            gx, gy, gyaw = self._active_goal
            self._draw_pose_arrow(painter, gx, gy, gyaw, QColor(253, 185, 36), label="Goal")

        if self._predock is not None:
            self._draw_pose_arrow(painter, *self._predock, QColor(54, 209, 124), label="Pre-dock")

        # 7. Robot body & heading
        if self._layers.get("robot", True) and self._robot_pose is not None:
            self._draw_robot(painter, *self._robot_pose)

        # 8. Active interactive tool overlay
        self._draw_tool_overlays(painter)

        # 9. HUD overlays (scale bar, compass, mode banner)
        self._draw_hud(painter)

        painter.end()

    def _draw_grid(self, painter: QPainter) -> None:
        # Determine visible world bounds from viewport corners
        corners = [
            self.screen_to_world(0, 0),
            self.screen_to_world(self.width(), 0),
            self.screen_to_world(0, self.height()),
            self.screen_to_world(self.width(), self.height()),
        ]
        min_x = min(c[0] for c in corners)
        max_x = max(c[0] for c in corners)
        min_y = min(c[1] for c in corners)
        max_y = max(c[1] for c in corners)

        # Adaptive grid spacing so lines stay visually comfortable
        spacing = self._config.grid_spacing_m
        while spacing * self.scale < 28.0:
            spacing *= 2.0
        while spacing * self.scale > 160.0 and spacing > 0.25:
            spacing *= 0.5

        x0 = math.floor(min_x / spacing) * spacing
        y0 = math.floor(min_y / spacing) * spacing

        painter.save()
        pen = QPen(QColor(60, 68, 84, 150), 1.0)
        painter.setPen(pen)

        x = x0
        steps = 0
        while x <= max_x and steps < 250:
            p1 = self.world_to_screen(x, min_y)
            p2 = self.world_to_screen(x, max_y)
            painter.drawLine(p1, p2)
            x += spacing
            steps += 1

        y = y0
        steps = 0
        while y <= max_y and steps < 250:
            p1 = self.world_to_screen(min_x, y)
            p2 = self.world_to_screen(max_x, y)
            painter.drawLine(p1, p2)
            y += spacing
            steps += 1

        # World origin axes (X red, Y green)
        origin = self.world_to_screen(0.0, 0.0)
        x_end = self.world_to_screen(0.6, 0.0)
        y_end = self.world_to_screen(0.0, 0.6)
        painter.setPen(QPen(QColor(235, 75, 75, 200), 2.2))
        painter.drawLine(origin, x_end)
        painter.setPen(QPen(QColor(75, 220, 110, 200), 2.2))
        painter.drawLine(origin, y_end)
        painter.restore()

    def _draw_occupancy(self, painter: QPainter, grid: GridLayerData) -> None:
        painter.save()
        painter.translate(grid.origin_x, grid.origin_y)
        if abs(grid.origin_yaw) > 1e-6:
            painter.rotate(math.degrees(grid.origin_yaw))
        painter.scale(grid.resolution, grid.resolution)
        painter.drawImage(0, 0, grid.image)
        painter.restore()

    def _draw_path(self, painter: QPainter, pts: np.ndarray) -> None:
        if len(pts) < 2:
            return
        screen_pts = self._batch_world_to_screen(pts)
        path = QPainterPath()
        path.moveTo(float(screen_pts[0, 0]), float(screen_pts[0, 1]))
        for i in range(1, len(screen_pts)):
            path.lineTo(float(screen_pts[i, 0]), float(screen_pts[i, 1]))

        painter.save()
        # Dark halo for readability on light maps
        painter.setPen(QPen(QColor(20, 28, 44, 190), 5.5, Qt.PenStyle.SolidLine,
                            Qt.PenCapStyle.RoundCap, Qt.PenJoinStyle.RoundJoin))
        painter.drawPath(path)
        painter.setPen(QPen(QColor(253, 185, 36), 3.2, Qt.PenStyle.SolidLine,
                            Qt.PenCapStyle.RoundCap, Qt.PenJoinStyle.RoundJoin))
        painter.drawPath(path)
        painter.restore()

    def _draw_polygon(self, painter: QPainter, pts: np.ndarray, color: QColor, width: float) -> None:
        if len(pts) < 3:
            return
        screen_pts = self._batch_world_to_screen(pts)
        poly = QPolygonF([QPointF(float(p[0]), float(p[1])) for p in screen_pts])
        painter.save()
        fill = QColor(color)
        fill.setAlpha(35)
        painter.setBrush(QBrush(fill))
        painter.setPen(QPen(color, width))
        painter.drawPolygon(poly)
        painter.restore()

    def _draw_scan(self, painter: QPainter, pts: np.ndarray, color: QColor, size: float) -> None:
        if len(pts) == 0:
            return
        screen_pts = self._batch_world_to_screen(pts)
        # Filter points outside viewport bounds for speed
        w, h = self.width(), self.height()
        mask = (
            (screen_pts[:, 0] >= -8) & (screen_pts[:, 0] <= w + 8) &
            (screen_pts[:, 1] >= -8) & (screen_pts[:, 1] <= h + 8)
        )
        vis = screen_pts[mask]
        if len(vis) == 0:
            return
        painter.save()
        painter.setPen(QPen(color, size, Qt.PenStyle.SolidLine, Qt.PenCapStyle.RoundCap))
        qpts = [QPointF(float(p[0]), float(p[1])) for p in vis]
        painter.drawPoints(qpts)
        painter.restore()

    def _batch_world_to_screen(self, pts: np.ndarray) -> np.ndarray:
        dx = pts[:, 0] - self.center_x
        dy = pts[:, 1] - self.center_y
        c = math.cos(self.rotation)
        s = math.sin(self.rotation)
        rx = c * dx - s * dy
        ry = s * dx + c * dy
        out = np.empty_like(pts, dtype=np.float64)
        out[:, 0] = self.width() * 0.5 + rx * self.scale
        out[:, 1] = self.height() * 0.5 - ry * self.scale
        return out

    def _draw_robot(self, painter: QPainter, x: float, y: float, yaw: float) -> None:
        half_l = 0.5 * self._config.robot_length
        half_w = 0.5 * self._config.robot_width
        c, s = math.cos(yaw), math.sin(yaw)

        def to_world(lx: float, ly: float) -> QPointF:
            return self.world_to_screen(x + c * lx - s * ly, y + s * lx + c * ly)

        # Rounded-front robot chassis polygon
        chassis = QPolygonF([
            to_world(half_l, 0.0),
            to_world(half_l * 0.65, half_w),
            to_world(-half_l, half_w),
            to_world(-half_l, -half_w),
            to_world(half_l * 0.65, -half_w),
        ])
        center = self.world_to_screen(x, y)
        nose = to_world(half_l * 1.15, 0.0)

        painter.save()
        painter.setBrush(QBrush(QColor(33, 64, 154, 225)))  # IUH Dark Blue
        painter.setPen(QPen(QColor(255, 255, 255), 2.2))
        painter.drawPolygon(chassis)

        # Heading arrow inside robot
        painter.setPen(QPen(QColor(253, 185, 36), 3.2, Qt.PenStyle.SolidLine, Qt.PenCapStyle.RoundCap))
        painter.drawLine(center, nose)
        painter.setBrush(QBrush(QColor(253, 185, 36)))
        painter.setPen(Qt.PenStyle.NoPen)
        painter.drawEllipse(center, 4.0, 4.0)
        painter.restore()

    def _draw_pose_arrow(
        self,
        painter: QPainter,
        x: float,
        y: float,
        yaw: float,
        color: QColor,
        length_m: float = 0.75,
        label: Optional[str] = None,
    ) -> None:
        p0 = self.world_to_screen(x, y)
        p1 = self.world_to_screen(x + math.cos(yaw) * length_m, y + math.sin(yaw) * length_m)

        # Ensure arrow is always visible even when zoomed far out
        dx = p1.x() - p0.x()
        dy = p1.y() - p0.y()
        pix_len = math.hypot(dx, dy)
        if pix_len < 36.0 and pix_len > 1e-3:
            ratio = 36.0 / pix_len
            p1 = QPointF(p0.x() + dx * ratio, p0.y() + dy * ratio)
            dx = p1.x() - p0.x()
            dy = p1.y() - p0.y()
            pix_len = 36.0

        painter.save()
        painter.setPen(QPen(color, 3.5, Qt.PenStyle.SolidLine, Qt.PenCapStyle.RoundCap))
        painter.drawLine(p0, p1)
        painter.setBrush(QBrush(color))
        painter.drawEllipse(p0, 6.0, 6.0)

        # Arrowhead
        if pix_len > 6.0:
            ux, uy = dx / pix_len, dy / pix_len
            head = 13.0
            wing = 7.0
            left = QPointF(p1.x() - ux * head - uy * wing, p1.y() - uy * head + ux * wing)
            right = QPointF(p1.x() - ux * head + uy * wing, p1.y() - uy * head - ux * wing)
            painter.setPen(Qt.PenStyle.NoPen)
            painter.drawPolygon(QPolygonF([p1, left, right]))

        if label:
            painter.setFont(QFont("Noto Sans", 11, QFont.Weight.Bold))
            painter.setPen(QColor(255, 255, 255))
            painter.drawText(QPointF(p0.x() + 10, p0.y() - 10), label)
        painter.restore()

    def _draw_tool_overlays(self, painter: QPainter) -> None:
        if self._drag_start_world is not None and self._drag_curr_world is not None:
            x0, y0 = self._drag_start_world
            x1, y1 = self._drag_curr_world
            dx, dy = x1 - x0, y1 - y0
            dist = math.hypot(dx, dy)
            yaw = math.atan2(dy, dx) if dist > 1e-3 else 0.0

            if self._mode == ToolMode.POSE_ESTIMATE:
                self._draw_pose_arrow(
                    painter, x0, y0, yaw, QColor(46, 224, 120),
                    length_m=max(0.5, dist),
                    label=f"Pose ({math.degrees(yaw):.0f}°)",
                )
            elif self._mode == ToolMode.NAV_GOAL:
                self._draw_pose_arrow(
                    painter, x0, y0, yaw, QColor(253, 185, 36),
                    length_m=max(0.5, dist),
                    label=f"Goal ({math.degrees(yaw):.0f}°)",
                )
            elif self._mode == ToolMode.MEASURE:
                self._draw_measure_ruler(painter, (x0, y0), (x1, y1))

        elif self._measure_points is not None:
            self._draw_measure_ruler(painter, self._measure_points[0], self._measure_points[1])

    def _draw_measure_ruler(
        self, painter: QPainter, a: Tuple[float, float], b: Tuple[float, float]
    ) -> None:
        pa = self.world_to_screen(a[0], a[1])
        pb = self.world_to_screen(b[0], b[1])
        dist = math.hypot(b[0] - a[0], b[1] - a[1])
        ang = math.degrees(math.atan2(b[1] - a[1], b[0] - a[0]))

        painter.save()
        pen = QPen(QColor(255, 220, 70), 2.8, Qt.PenStyle.DashLine)
        painter.setPen(pen)
        painter.drawLine(pa, pb)

        painter.setBrush(QBrush(QColor(255, 220, 70)))
        painter.setPen(QPen(QColor(20, 24, 32), 1.5))
        painter.drawEllipse(pa, 5.5, 5.5)
        painter.drawEllipse(pb, 5.5, 5.5)

        mid = QPointF(0.5 * (pa.x() + pb.x()), 0.5 * (pa.y() + pb.y()) - 14.0)
        text = f"{dist:.2f} m  ({ang:.0f}°)"
        painter.setFont(QFont("Noto Sans", 12, QFont.Weight.Bold))
        fm = painter.fontMetrics()
        rect = fm.boundingRect(text).adjusted(-10, -5, 10, 5)
        box = QRectF(mid.x() - rect.width() * 0.5, mid.y() - rect.height() * 0.5,
                     rect.width(), rect.height())
        painter.setBrush(QBrush(QColor(20, 26, 38, 220)))
        painter.setPen(QPen(QColor(255, 220, 70), 1.5))
        painter.drawRoundedRect(box, 8, 8)
        painter.setPen(QColor(255, 255, 255))
        painter.drawText(box, Qt.AlignmentFlag.AlignCenter, text)
        painter.restore()

    def _draw_hud(self, painter: QPainter) -> None:
        painter.save()
        # Mode hint pill at top-center
        if self._mode != ToolMode.VIEW:
            hints = {
                ToolMode.POSE_ESTIMATE: "Chạm & kéo để đặt 2D Pose Estimate (vị trí + hướng)",
                ToolMode.NAV_GOAL: "Chạm & kéo để chọn điểm đích Nav2 Goal",
                ToolMode.MEASURE: "Chạm & kéo giữa 2 điểm để đo khoảng cách",
            }
            text = hints[self._mode]
            painter.setFont(QFont("Noto Sans", 12, QFont.Weight.DemiBold))
            fm = painter.fontMetrics()
            w = fm.horizontalAdvance(text) + 28
            h = 34
            rect = QRectF((self.width() - w) * 0.5, 12, w, h)
            painter.setBrush(QBrush(QColor(33, 64, 154, 230)))
            painter.setPen(QPen(QColor(253, 185, 36), 1.8))
            painter.drawRoundedRect(rect, 10, 10)
            painter.setPen(QColor(255, 255, 255))
            painter.drawText(rect, Qt.AlignmentFlag.AlignCenter, text)

        # Scale bar + rotation indicator at bottom-left
        bar_m = 1.0
        for candidate in (0.2, 0.5, 1.0, 2.0, 5.0, 10.0):
            if candidate * self.scale >= 60.0:
                bar_m = candidate
                break
        bar_px = bar_m * self.scale
        bx, by = 18.0, float(self.height() - 20)

        painter.setBrush(QBrush(QColor(18, 22, 30, 185)))
        painter.setPen(Qt.PenStyle.NoPen)
        bg_w = max(130.0, bar_px + 24.0)
        painter.drawRoundedRect(QRectF(bx - 10, by - 34, bg_w, 42), 8, 8)

        painter.setPen(QPen(QColor(235, 240, 250), 2.2))
        painter.drawLine(QPointF(bx, by), QPointF(bx + bar_px, by))
        painter.drawLine(QPointF(bx, by - 5), QPointF(bx, by + 3))
        painter.drawLine(QPointF(bx + bar_px, by - 5), QPointF(bx + bar_px, by + 3))

        painter.setFont(QFont("Noto Sans", 10, QFont.Weight.DemiBold))
        rot_deg = math.degrees(self.rotation)
        painter.drawText(QPointF(bx, by - 12), f"{bar_m:g} m  |  {rot_deg:+.0f}°")
        painter.restore()
