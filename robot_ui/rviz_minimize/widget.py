"""Embeddable PyQt6 widget combining MapCanvas, touch toolbar, layer drawer, and ROS 2 bridge."""
import math
from typing import Callable, Dict, Optional

from PyQt6.QtCore import Qt, QTimer, pyqtSignal
from PyQt6.QtWidgets import (
    QButtonGroup,
    QCheckBox,
    QFrame,
    QHBoxLayout,
    QLabel,
    QPushButton,
    QVBoxLayout,
    QWidget,
)

from .canvas import MapCanvas, ToolMode
from .config import RvizConfig
from .style import RVIZ_MINIMIZE_STYLESHEET


LAYER_ITEMS = [
    ("map", "Bản đồ tĩnh (/map)"),
    ("global_costmap", "Global Costmap"),
    ("local_costmap", "Local Costmap"),
    ("plan", "Đường đi (/plan)"),
    ("footprint", "Footprint robot"),
    ("robot", "Biểu tượng Robot"),
    ("merged_scan", "LiDAR ghép (/merged)"),
    ("front_scan", "LiDAR trước"),
    ("rear_scan", "LiDAR sau"),
    ("grid", "Lưới tọa độ (Grid)"),
]


class RvizMinimizeWidget(QWidget):
    """Lightweight 2D RViz replacement widget.

    Can be embedded directly inside startup_layout.py (passing its existing `ros_node`)
    or hosted inside RvizMinimizeWindow as a standalone application.
    """

    log_message = pyqtSignal(str)

    def __init__(
        self,
        config: Optional[RvizConfig] = None,
        ros_node=None,
        demo_mode: bool = False,
        on_log: Optional[Callable[[str], None]] = None,
        parent: Optional[QWidget] = None,
    ) -> None:
        super().__init__(parent)
        self.setObjectName("rviz-minimize-root")
        self.setStyleSheet(RVIZ_MINIMIZE_STYLESHEET)

        self._config = config or RvizConfig()
        self._demo_mode = demo_mode
        self._on_log = on_log
        self._bridge = None
        self._layer_checks: Dict[str, QCheckBox] = {}

        self._build_ui()
        self._wire_canvas_signals()

        # Throttled repaint timer keeps CPU usage low even with 40 Hz LiDAR + costmaps
        interval_ms = max(16, int(round(1000.0 / max(1, self._config.max_fps))))
        self._repaint_timer = QTimer(self)
        self._repaint_timer.timeout.connect(self.canvas.flush_repaint)
        self._repaint_timer.start(interval_ms)

        self._start_bridge(ros_node=ros_node, demo_mode=demo_mode)

    # ------------------------------------------------------------------
    # UI Construction
    # ------------------------------------------------------------------
    def _build_ui(self) -> None:
        root = QVBoxLayout(self)
        root.setContentsMargins(0, 0, 0, 0)
        root.setSpacing(0)

        self.canvas = MapCanvas(self._config, self)

        # Top toolbar
        toolbar = QWidget()
        toolbar.setObjectName("rviz-toolbar")
        tb = QHBoxLayout(toolbar)
        tb.setContentsMargins(10, 8, 10, 8)
        tb.setSpacing(8)

        self._mode_group = QButtonGroup(self)
        self._mode_group.setExclusive(True)

        self._btn_view = QPushButton("Di chuyển")
        self._btn_view.setCheckable(True)
        self._btn_view.setChecked(True)
        self._btn_view.clicked.connect(lambda: self.canvas.set_mode(ToolMode.VIEW))

        self._btn_pose = QPushButton("2D Pose")
        self._btn_pose.setObjectName("pose-btn")
        self._btn_pose.setCheckable(True)
        self._btn_pose.clicked.connect(lambda: self.canvas.set_mode(ToolMode.POSE_ESTIMATE))

        self._btn_goal = QPushButton("Nav2 Goal")
        self._btn_goal.setObjectName("goal-btn")
        self._btn_goal.setCheckable(True)
        self._btn_goal.clicked.connect(lambda: self.canvas.set_mode(ToolMode.NAV_GOAL))

        self._btn_measure = QPushButton("Đo")
        self._btn_measure.setCheckable(True)
        self._btn_measure.clicked.connect(lambda: self.canvas.set_mode(ToolMode.MEASURE))

        for btn in (self._btn_view, self._btn_pose, self._btn_goal, self._btn_measure):
            self._mode_group.addButton(btn)
            tb.addWidget(btn)

        tb.addWidget(self._vsep())

        # Quick view buttons
        btn_zoom_out = QPushButton("−")
        btn_zoom_out.setFixedWidth(46)
        btn_zoom_out.clicked.connect(lambda: self.canvas.zoom_by(1.0 / 1.25))
        tb.addWidget(btn_zoom_out)

        btn_zoom_in = QPushButton("+")
        btn_zoom_in.setFixedWidth(46)
        btn_zoom_in.clicked.connect(lambda: self.canvas.zoom_by(1.25))
        tb.addWidget(btn_zoom_in)

        btn_fit = QPushButton("Vừa bản đồ")
        btn_fit.clicked.connect(self.canvas.fit_map)
        tb.addWidget(btn_fit)

        self._btn_follow = QPushButton("Bám robot")
        self._btn_follow.setCheckable(True)
        self._btn_follow.toggled.connect(self.canvas.set_follow_robot)
        tb.addWidget(self._btn_follow)

        btn_reset_rot = QPushButton("0°")
        btn_reset_rot.setFixedWidth(48)
        btn_reset_rot.setToolTip("Đặt lại góc xoay bản đồ về 0°")
        btn_reset_rot.clicked.connect(self.canvas.reset_rotation)
        tb.addWidget(btn_reset_rot)

        tb.addStretch(1)

        self._btn_cancel_goal = QPushButton("Hủy Goal")
        self._btn_cancel_goal.setObjectName("cancel-goal-btn")
        self._btn_cancel_goal.setEnabled(False)
        self._btn_cancel_goal.clicked.connect(self.cancel_goal)
        tb.addWidget(self._btn_cancel_goal)

        self._btn_layers = QPushButton("Lớp hiển thị")
        self._btn_layers.setCheckable(True)
        self._btn_layers.setChecked(False)
        self._btn_layers.toggled.connect(self._toggle_layer_drawer)
        tb.addWidget(self._btn_layers)

        root.addWidget(toolbar)

        # Center area: MapCanvas + collapsible Layer Drawer
        center = QHBoxLayout()
        center.setContentsMargins(0, 0, 0, 0)
        center.setSpacing(0)

        center.addWidget(self.canvas, 1)

        self._drawer = QWidget()
        self._drawer.setObjectName("rviz-layer-drawer")
        self._drawer.setFixedWidth(250)
        self._drawer.setVisible(False)
        dlay = QVBoxLayout(self._drawer)
        dlay.setContentsMargins(14, 14, 14, 14)
        dlay.setSpacing(4)

        title = QLabel("Lớp hiển thị")
        title.setObjectName("drawer-title")
        dlay.addWidget(title)

        for key, label in LAYER_ITEMS:
            cb = QCheckBox(label)
            cb.setChecked(self.canvas.is_layer_visible(key))
            cb.toggled.connect(lambda checked, k=key: self.canvas.set_layer_visible(k, checked))
            self._layer_checks[key] = cb
            dlay.addWidget(cb)

        dlay.addStretch(1)
        hint = QLabel(
            "Cảm ứng:\n"
            "• 1 ngón: kéo bản đồ\n"
            "• 2 ngón chụm/mở: zoom\n"
            "• 2 ngón xoay: xoay bản đồ"
        )
        hint.setWordWrap(True)
        hint.setStyleSheet("color: #526580; font-size: 12px;")
        dlay.addWidget(hint)

        center.addWidget(self._drawer)
        root.addLayout(center, 1)

        # Bottom status bar
        statusbar = QWidget()
        statusbar.setObjectName("rviz-statusbar")
        sb = QHBoxLayout(statusbar)
        sb.setContentsMargins(12, 6, 12, 6)
        sb.setSpacing(14)

        self._nav_pill = QLabel("Đang khởi tạo...")
        self._nav_pill.setObjectName("nav-pill")
        sb.addWidget(self._nav_pill)

        self._pose_label = QLabel("Robot: chưa có vị trí")
        sb.addWidget(self._pose_label)

        self._measure_label = QLabel("")
        sb.addWidget(self._measure_label)

        sb.addStretch(1)

        touch_tip = QLabel("1 ngón: kéo  |  2 ngón: zoom & xoay")
        sb.addWidget(touch_tip)

        root.addWidget(statusbar)

    @staticmethod
    def _vsep() -> QFrame:
        sep = QFrame()
        sep.setFrameShape(QFrame.Shape.VLine)
        sep.setStyleSheet("color: #d7e0ec;")
        return sep

    def _toggle_layer_drawer(self, checked: bool) -> None:
        self._drawer.setVisible(checked)

    # ------------------------------------------------------------------
    # Wiring & Bridge Lifecycle
    # ------------------------------------------------------------------
    def _wire_canvas_signals(self) -> None:
        self.canvas.mode_changed.connect(self._on_mode_changed)
        self.canvas.pose_estimate_requested.connect(self._on_pose_estimate)
        self.canvas.nav_goal_requested.connect(self._on_nav_goal)
        self.canvas.measurement_changed.connect(self._on_measurement_changed)

    def _start_bridge(self, ros_node=None, demo_mode: bool = False) -> None:
        if demo_mode:
            from .demo import DemoBridge
            bridge = DemoBridge(self)
            self._connect_bridge(bridge)
            bridge.start()
            self._bridge = bridge
            return

        try:
            from .ros_bridge import RvizRosBridge
            bridge = RvizRosBridge(
                config=self._config,
                ros_node=ros_node,
                layer_enabled_fn=self.canvas.is_layer_visible,
                parent=self,
            )
            self._connect_bridge(bridge)
            self._bridge = bridge
        except Exception as exc:
            self._nav_pill.setText("Không tìm thấy ROS 2 (dùng --demo để thử)")
            self._emit_log(f"Không thể kết nối ROS 2: {exc}")

    def _connect_bridge(self, bridge) -> None:
        bridge.map_updated.connect(self.canvas.set_map_grid)
        bridge.global_costmap_updated.connect(self.canvas.set_global_costmap)
        bridge.local_costmap_updated.connect(self.canvas.set_local_costmap)
        bridge.plan_updated.connect(self.canvas.set_plan)
        bridge.footprint_updated.connect(self.canvas.set_footprint)
        bridge.scan_updated.connect(self.canvas.set_scan)
        bridge.robot_pose_updated.connect(self._on_robot_pose)
        bridge.nav_status_changed.connect(self._on_nav_status)
        bridge.log_message.connect(self._emit_log)

    def _on_mode_changed(self, mode_value: str) -> None:
        mapping = {
            ToolMode.VIEW.value: self._btn_view,
            ToolMode.POSE_ESTIMATE.value: self._btn_pose,
            ToolMode.NAV_GOAL.value: self._btn_goal,
            ToolMode.MEASURE.value: self._btn_measure,
        }
        btn = mapping.get(mode_value)
        if btn is not None and not btn.isChecked():
            btn.setChecked(True)
        if mode_value != ToolMode.MEASURE.value:
            self._measure_label.setText("")

    def _on_robot_pose(self, pose) -> None:
        self.canvas.set_robot_pose(pose)
        if pose is not None:
            x, y, yaw = pose
            self._pose_label.setText(f"Robot: x={x:.2f} m, y={y:.2f} m, yaw={math.degrees(yaw):.0f}°")
        # Sync follow button if user panned away
        if self._btn_follow.isChecked() != self.canvas.follow_robot:
            self._btn_follow.blockSignals(True)
            self._btn_follow.setChecked(self.canvas.follow_robot)
            self._btn_follow.blockSignals(False)

    def _on_nav_status(self, text: str, navigating: bool) -> None:
        self._nav_pill.setText(text)
        self._btn_cancel_goal.setEnabled(navigating)
        if not navigating and ("đến đích" in text.lower() or "hủy" in text.lower()):
            self.canvas.set_active_goal(None)

    def _on_pose_estimate(self, x: float, y: float, yaw: float) -> None:
        if self._bridge is not None:
            self._bridge.publish_initial_pose(x, y, yaw)

    def _on_nav_goal(self, x: float, y: float, yaw: float) -> None:
        if self._bridge is not None:
            self._bridge.send_nav_goal(x, y, yaw)

    def _on_measurement_changed(self, dist: float, dx: float, dy: float, ang: float) -> None:
        self._measure_label.setText(f"Đo: {dist:.2f} m (dx={dx:+.2f}, dy={dy:+.2f}, {ang:.0f}°)")

    def _emit_log(self, message: str) -> None:
        self.log_message.emit(message)
        if self._on_log is not None:
            self._on_log(message)

    def set_goal_enabled(self, enabled: bool) -> None:
        """Khóa Nav2 Goal lúc đang docking: mục tiêu mới sẽ đẩy mất mục tiêu của docking."""
        self._btn_goal.setEnabled(enabled)
        if not enabled and self.canvas.mode is ToolMode.NAV_GOAL:
            self.canvas.set_mode(ToolMode.VIEW)

    def cancel_goal(self) -> None:
        if self._bridge is not None:
            self._bridge.cancel_nav_goal()
        self.canvas.set_active_goal(None)

    def shutdown(self) -> None:
        self._repaint_timer.stop()
        if self._bridge is not None:
            self._bridge.shutdown()
            self._bridge = None
