"""ROS 2 bridge for rviz_minimize.

Supports either:
- Sharing an existing rclpy.node.Node (e.g. startup_layout.py's self._ros_node) for
  zero extra process/node overhead, or
- Creating and spinning its own lightweight Node when launched standalone.
"""
import math
from typing import Callable, Optional, Tuple

import numpy as np
from PyQt6.QtCore import QObject, QTimer, pyqtSignal

from .config import RvizConfig
from .occupancy import (
    GLOBAL_COSTMAP_LUT,
    LOCAL_COSTMAP_LUT,
    MAP_LUT,
    GridLayerData,
)
from .tf_tree import LightTFTree, quaternion_from_yaw, yaw_from_quaternion


def _transform_points_xy(mat: np.ndarray, pts_xy: np.ndarray) -> np.ndarray:
    """Transform (N, 2) planar points (z=0) by a 4x4 homogeneous matrix into (N, 2)."""
    if len(pts_xy) == 0:
        return pts_xy
    r00, r01, tx = float(mat[0, 0]), float(mat[0, 1]), float(mat[0, 3])
    r10, r11, ty = float(mat[1, 0]), float(mat[1, 1]), float(mat[1, 3])
    out = np.empty_like(pts_xy, dtype=np.float64)
    out[:, 0] = r00 * pts_xy[:, 0] + r01 * pts_xy[:, 1] + tx
    out[:, 1] = r10 * pts_xy[:, 0] + r11 * pts_xy[:, 1] + ty
    return out


class RvizRosBridge(QObject):
    """Subscribes to Nav2 topics, maintains TF tree, and sends Pose Estimate / Nav2 Goals."""

    map_updated = pyqtSignal(object)            # GridLayerData
    global_costmap_updated = pyqtSignal(object) # GridLayerData
    local_costmap_updated = pyqtSignal(object)  # GridLayerData
    plan_updated = pyqtSignal(object)           # np.ndarray (N, 2)
    footprint_updated = pyqtSignal(str, object) # ("global"|"local", np.ndarray)
    scan_updated = pyqtSignal(str, object)      # (layer_key, np.ndarray)
    robot_pose_updated = pyqtSignal(object)     # (x, y, yaw)
    nav_status_changed = pyqtSignal(str, bool)  # (status_text, is_navigating)
    log_message = pyqtSignal(str)

    def __init__(
        self,
        config: RvizConfig,
        ros_node=None,
        layer_enabled_fn: Optional[Callable[[str], bool]] = None,
        parent: Optional[QObject] = None,
    ) -> None:
        super().__init__(parent)
        self._config = config
        self._layer_enabled = layer_enabled_fn or (lambda _name: True)
        self._tf = LightTFTree()
        self._map_grid: Optional[GridLayerData] = None
        self._global_costmap: Optional[GridLayerData] = None
        self._local_costmap: Optional[GridLayerData] = None
        self._has_tf_pose: bool = False
        self._goal_handle = None
        self._navigating: bool = False

        # Lazy-import ROS 2 so the rest of the package works in offline/demo/test mode
        import rclpy
        from rclpy.action import ActionClient
        from rclpy.node import Node
        from rclpy.qos import (
            DurabilityPolicy,
            HistoryPolicy,
            QoSProfile,
            ReliabilityPolicy,
            qos_profile_sensor_data,
        )
        from action_msgs.msg import GoalStatus
        from geometry_msgs.msg import PolygonStamped, PoseWithCovarianceStamped
        from nav2_msgs.action import NavigateToPose
        from nav_msgs.msg import OccupancyGrid, Path
        from sensor_msgs.msg import LaserScan
        from tf2_msgs.msg import TFMessage

        try:
            from map_msgs.msg import OccupancyGridUpdate
        except ImportError:
            OccupancyGridUpdate = None

        self._rclpy = rclpy
        self._GoalStatus = GoalStatus
        self._PoseWithCovarianceStamped = PoseWithCovarianceStamped
        self._NavigateToPose = NavigateToPose

        self._owns_node = ros_node is None
        self._owns_rclpy = False
        if self._owns_node:
            if not rclpy.ok():
                rclpy.init(args=None)
                self._owns_rclpy = True
            self._node = Node("rviz_minimize_node")
        else:
            self._node = ros_node

        self._subs = []
        self._pubs = []

        qos_transient = QoSProfile(
            depth=1,
            history=HistoryPolicy.KEEP_LAST,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        qos_reliable = QoSProfile(
            depth=5,
            history=HistoryPolicy.KEEP_LAST,
            durability=DurabilityPolicy.VOLATILE,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        qos_tf = QoSProfile(
            depth=50,
            history=HistoryPolicy.KEEP_LAST,
            durability=DurabilityPolicy.VOLATILE,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        qos_tf_static = QoSProfile(
            depth=50,
            history=HistoryPolicy.KEEP_LAST,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )

        # TF
        self._subs.append(self._node.create_subscription(TFMessage, "/tf", self._on_tf, qos_tf))
        self._subs.append(
            self._node.create_subscription(TFMessage, "/tf_static", self._on_tf, qos_tf_static)
        )

        # Map & Costmaps
        self._subs.append(
            self._node.create_subscription(OccupancyGrid, config.map_topic, self._on_map, qos_transient)
        )
        self._subs.append(
            self._node.create_subscription(
                OccupancyGrid, config.global_costmap_topic, self._on_global_costmap, qos_transient
            )
        )
        self._subs.append(
            self._node.create_subscription(
                OccupancyGrid, config.local_costmap_topic, self._on_local_costmap, qos_transient
            )
        )
        if OccupancyGridUpdate is not None:
            self._subs.append(
                self._node.create_subscription(
                    OccupancyGridUpdate,
                    config.global_costmap_updates_topic,
                    self._on_global_costmap_update,
                    qos_reliable,
                )
            )
            self._subs.append(
                self._node.create_subscription(
                    OccupancyGridUpdate,
                    config.local_costmap_updates_topic,
                    self._on_local_costmap_update,
                    qos_reliable,
                )
            )

        # Path, footprints, AMCL pose fallback
        self._subs.append(
            self._node.create_subscription(Path, config.plan_topic, self._on_plan, qos_reliable)
        )
        # Đường lùi vào dock vẽ chung lớp với đường của Nav2: hai đường không bao giờ chạy cùng lúc.
        self._subs.append(
            self._node.create_subscription(Path, "/dock/path", self._on_plan, qos_reliable)
        )
        self._subs.append(
            self._node.create_subscription(
                PolygonStamped,
                config.global_footprint_topic,
                lambda msg: self._on_footprint("global", msg),
                qos_reliable,
            )
        )
        self._subs.append(
            self._node.create_subscription(
                PolygonStamped,
                config.local_footprint_topic,
                lambda msg: self._on_footprint("local", msg),
                qos_reliable,
            )
        )
        self._subs.append(
            self._node.create_subscription(
                PoseWithCovarianceStamped, config.pose_topic, self._on_amcl_pose, qos_transient
            )
        )

        # LiDAR scans
        for key, topic in (
            ("merged_scan", config.merged_scan_topic),
            ("front_scan", config.front_scan_topic),
            ("rear_scan", config.rear_scan_topic),
        ):
            if topic:
                self._subs.append(
                    self._node.create_subscription(
                        LaserScan,
                        topic,
                        lambda msg, k=key: self._on_scan(k, msg),
                        qos_profile_sensor_data,
                    )
                )

        # Publishers & Nav2 Action Client
        self._initialpose_pub = self._node.create_publisher(
            PoseWithCovarianceStamped, config.initialpose_topic, 5
        )
        self._pubs.append(self._initialpose_pub)
        self._nav_client = ActionClient(self._node, NavigateToPose, config.navigate_action)

        # Spin timer (only if we own the node) + status poll timer
        self._spin_timer: Optional[QTimer] = None
        if self._owns_node:
            self._spin_timer = QTimer(self)
            self._spin_timer.timeout.connect(self._spin_once)
            self._spin_timer.start(25)

        self._status_timer = QTimer(self)
        self._status_timer.timeout.connect(self._poll_status)
        self._status_timer.start(500)

    # ------------------------------------------------------------------
    # ROS Callbacks
    # ------------------------------------------------------------------
    def _spin_once(self) -> None:
        if self._rclpy.ok():
            self._rclpy.spin_once(self._node, timeout_sec=0.0)

    def _poll_status(self) -> None:
        if not self._rclpy.ok():
            return
        if not self._navigating:
            ready = self._nav_client.server_is_ready()
            self.nav_status_changed.emit(
                "Nav2 sẵn sàng" if ready else "Chờ Nav2...",
                False,
            )

    def _on_tf(self, msg) -> None:
        for tf in msg.transforms:
            t = tf.transform.translation
            r = tf.transform.rotation
            self._tf.set_transform(
                tf.header.frame_id,
                tf.child_frame_id,
                t.x, t.y, t.z,
                r.x, r.y, r.z, r.w,
            )
        pose = self._tf.lookup_2d(self._config.map_frame, self._config.base_frame)
        if pose is not None:
            self._has_tf_pose = True
            self.robot_pose_updated.emit(pose)

    def _on_amcl_pose(self, msg) -> None:
        if self._has_tf_pose:
            return
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        yaw = yaw_from_quaternion(q.x, q.y, q.z, q.w)
        self.robot_pose_updated.emit((float(p.x), float(p.y), yaw))

    def _grid_from_msg(self, msg, lut: np.ndarray) -> Optional[GridLayerData]:
        w = int(msg.info.width)
        h = int(msg.info.height)
        res = float(msg.info.resolution)
        if w <= 0 or h <= 0 or res <= 0.0 or len(msg.data) != w * h:
            return None
        origin = msg.info.origin
        ox, oy = float(origin.position.x), float(origin.position.y)
        oyaw = yaw_from_quaternion(
            origin.orientation.x, origin.orientation.y,
            origin.orientation.z, origin.orientation.w,
        )
        # Transform origin into map_frame if grid is published in another frame (e.g. odom)
        frame = msg.header.frame_id.lstrip("/") or self._config.map_frame
        if frame != self._config.map_frame.lstrip("/"):
            tf_mat = self._tf.lookup(self._config.map_frame, frame)
            if tf_mat is not None:
                from .tf_tree import make_transform, yaw_from_matrix
                orig_mat = make_transform(
                    ox, oy, 0.0,
                    origin.orientation.x, origin.orientation.y,
                    origin.orientation.z, origin.orientation.w,
                )
                combined = tf_mat @ orig_mat
                ox = float(combined[0, 3])
                oy = float(combined[1, 3])
                oyaw = yaw_from_matrix(combined)
        return GridLayerData.from_array(msg.data, w, h, res, ox, oy, oyaw, frame, lut)

    def _on_map(self, msg) -> None:
        grid = self._grid_from_msg(msg, MAP_LUT)
        if grid is not None:
            self._map_grid = grid
            self.map_updated.emit(grid)

    def _on_global_costmap(self, msg) -> None:
        if not self._layer_enabled("global_costmap"):
            return
        grid = self._grid_from_msg(msg, GLOBAL_COSTMAP_LUT)
        if grid is not None:
            self._global_costmap = grid
            self.global_costmap_updated.emit(grid)

    def _on_global_costmap_update(self, msg) -> None:
        if not self._layer_enabled("global_costmap") or self._global_costmap is None:
            return
        if self._global_costmap.apply_patch(
            int(msg.x), int(msg.y), int(msg.width), int(msg.height), msg.data, GLOBAL_COSTMAP_LUT
        ):
            self.global_costmap_updated.emit(self._global_costmap)

    def _on_local_costmap(self, msg) -> None:
        if not self._layer_enabled("local_costmap"):
            return
        grid = self._grid_from_msg(msg, LOCAL_COSTMAP_LUT)
        if grid is not None:
            self._local_costmap = grid
            self.local_costmap_updated.emit(grid)

    def _on_local_costmap_update(self, msg) -> None:
        if not self._layer_enabled("local_costmap") or self._local_costmap is None:
            return
        if self._local_costmap.apply_patch(
            int(msg.x), int(msg.y), int(msg.width), int(msg.height), msg.data, LOCAL_COSTMAP_LUT
        ):
            self.local_costmap_updated.emit(self._local_costmap)

    def _on_plan(self, msg) -> None:
        if not msg.poses:
            self.plan_updated.emit(None)
            return
        pts = np.array(
            [(p.pose.position.x, p.pose.position.y) for p in msg.poses],
            dtype=np.float64,
        )
        frame = msg.header.frame_id.lstrip("/")
        if frame and frame != self._config.map_frame.lstrip("/"):
            mat = self._tf.lookup(self._config.map_frame, frame)
            if mat is not None:
                pts = _transform_points_xy(mat, pts)
        self.plan_updated.emit(pts)

    def _on_footprint(self, kind: str, msg) -> None:
        if not self._layer_enabled("footprint"):
            return
        pts_list = msg.polygon.points
        if not pts_list:
            self.footprint_updated.emit(kind, None)
            return
        pts = np.array([(p.x, p.y) for p in pts_list], dtype=np.float64)
        frame = msg.header.frame_id.lstrip("/")
        if frame and frame != self._config.map_frame.lstrip("/"):
            mat = self._tf.lookup(self._config.map_frame, frame)
            if mat is None:
                return
            pts = _transform_points_xy(mat, pts)
        self.footprint_updated.emit(kind, pts)

    def _on_scan(self, layer_key: str, msg) -> None:
        if not self._layer_enabled(layer_key):
            return
        ranges = np.asarray(msg.ranges, dtype=np.float64)
        if ranges.size == 0:
            return
        valid = np.isfinite(ranges) & (ranges >= max(0.02, msg.range_min)) & (ranges <= msg.range_max)
        if not np.any(valid):
            return
        idx = np.nonzero(valid)[0]
        angles = msg.angle_min + idx * msg.angle_increment
        r = ranges[idx]
        pts = np.empty((r.size, 2), dtype=np.float64)
        pts[:, 0] = r * np.cos(angles)
        pts[:, 1] = r * np.sin(angles)

        frame = msg.header.frame_id.lstrip("/")
        if frame and frame != self._config.map_frame.lstrip("/"):
            mat = self._tf.lookup(self._config.map_frame, frame)
            if mat is None:
                return
            pts = _transform_points_xy(mat, pts)
        self.scan_updated.emit(layer_key, pts)

    # ------------------------------------------------------------------
    # Outgoing Nav2 Actions / Topics
    # ------------------------------------------------------------------
    def publish_initial_pose(self, x: float, y: float, yaw: float) -> None:
        msg = self._PoseWithCovarianceStamped()
        msg.header.stamp = self._node.get_clock().now().to_msg()
        msg.header.frame_id = self._config.map_frame
        msg.pose.pose.position.x = float(x)
        msg.pose.pose.position.y = float(y)
        msg.pose.pose.position.z = 0.0
        qx, qy, qz, qw = quaternion_from_yaw(yaw)
        msg.pose.pose.orientation.x = qx
        msg.pose.pose.orientation.y = qy
        msg.pose.pose.orientation.z = qz
        msg.pose.pose.orientation.w = qw
        cov = [0.0] * 36
        cov[0] = self._config.initialpose_cov_x
        cov[7] = self._config.initialpose_cov_y
        cov[35] = self._config.initialpose_cov_yaw
        msg.pose.covariance = cov
        self._initialpose_pub.publish(msg)
        self.log_message.emit(
            f"Đã gửi 2D Pose Estimate: ({x:.2f}, {y:.2f}, {math.degrees(yaw):.0f}°)"
        )

    def send_nav_goal(self, x: float, y: float, yaw: float) -> None:
        if not self._nav_client.server_is_ready():
            self.log_message.emit("Nav2 chưa sẵn sàng để nhận mục tiêu.")
            self.nav_status_changed.emit("Nav2 chưa sẵn sàng", False)
            return
        goal = self._NavigateToPose.Goal()
        goal.pose.header.stamp = self._node.get_clock().now().to_msg()
        goal.pose.header.frame_id = self._config.map_frame
        goal.pose.pose.position.x = float(x)
        goal.pose.pose.position.y = float(y)
        goal.pose.pose.position.z = 0.0
        qx, qy, qz, qw = quaternion_from_yaw(yaw)
        goal.pose.pose.orientation.x = qx
        goal.pose.pose.orientation.y = qy
        goal.pose.pose.orientation.z = qz
        goal.pose.pose.orientation.w = qw

        self._navigating = True
        self.nav_status_changed.emit("Đang gửi Nav2 Goal...", True)
        future = self._nav_client.send_goal_async(goal)
        future.add_done_callback(self._on_goal_response)
        self.log_message.emit(
            f"Đã gửi Nav2 Goal: ({x:.2f}, {y:.2f}, {math.degrees(yaw):.0f}°)"
        )

    def _on_goal_response(self, future) -> None:
        try:
            handle = future.result()
        except Exception as exc:
            self._navigating = False
            self.nav_status_changed.emit("Lỗi gửi Goal", False)
            self.log_message.emit(f"Lỗi gửi Nav2 Goal: {exc}")
            return
        if not handle or not handle.accepted:
            self._navigating = False
            self.nav_status_changed.emit("Nav2 từ chối Goal", False)
            return
        self._goal_handle = handle
        self.nav_status_changed.emit("Đang điều hướng...", True)
        result_future = handle.get_result_async()
        result_future.add_done_callback(self._on_goal_result)

    def _on_goal_result(self, future) -> None:
        self._navigating = False
        self._goal_handle = None
        try:
            status = future.result().status
            if status == self._GoalStatus.STATUS_SUCCEEDED:
                self.nav_status_changed.emit("Đã đến đích", False)
            elif status == self._GoalStatus.STATUS_CANCELED:
                self.nav_status_changed.emit("Đã hủy mục tiêu", False)
            else:
                self.nav_status_changed.emit("Điều hướng thất bại", False)
        except Exception as exc:
            self.nav_status_changed.emit(f"Lỗi kết quả: {exc}", False)

    def cancel_nav_goal(self) -> None:
        if self._goal_handle is not None:
            self._goal_handle.cancel_goal_async()
            self.nav_status_changed.emit("Đang hủy mục tiêu...", False)
            self.log_message.emit("Đã yêu cầu hủy Nav2 Goal.")
        self._navigating = False

    def shutdown(self) -> None:
        if self._spin_timer is not None:
            self._spin_timer.stop()
        self._status_timer.stop()
        for sub in self._subs:
            try:
                self._node.destroy_subscription(sub)
            except Exception:
                pass
        for pub in self._pubs:
            try:
                self._node.destroy_publisher(pub)
            except Exception:
                pass
        try:
            self._nav_client.destroy()
        except Exception:
            pass
        self._subs.clear()
        self._pubs.clear()
        if self._owns_node:
            try:
                self._node.destroy_node()
            except Exception:
                pass
        if self._owns_rclpy and self._rclpy.ok():
            try:
                self._rclpy.shutdown()
            except Exception:
                pass
