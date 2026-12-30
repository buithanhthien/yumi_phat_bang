#!/usr/bin/env python3
"""Bảng điều khiển robot: bản đồ, waypoint và Nav2 trên ROS 2 Jazzy."""
import os

# Use the same ROS domain as the STM32 and inherited launch processes.
os.environ["ROS_DOMAIN_ID"] = "0"

import json
import re
import math
import time
import uuid
import signal
import shlex
import subprocess
import sys
import threading
import html
from pathlib import Path
from PyQt6.QtWidgets import (QApplication, QMainWindow, QWidget, QVBoxLayout,
    QHBoxLayout, QGridLayout, QPushButton, QLabel, QTextEdit, QStackedWidget,
    QButtonGroup, QMessageBox, QDialog, QFrame)
from PyQt6.QtCore import QTimer, Qt, QSize, pyqtSignal, QObject
from PyQt6.QtGui import QFont, QTextCursor
from ament_index_python.packages import PackageNotFoundError, get_package_prefix
import rclpy
from rclpy.node import Node
from rclpy.signals import SignalHandlerOptions
from rclpy.action import ActionClient
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, qos_profile_sensor_data
from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from std_srvs.srv import Empty, Trigger
from rclpy.parameter_client import AsyncParameterClient
import map_utils
from action_msgs.msg import GoalStatus
from action_msgs.srv import CancelGoal
from nav2_msgs.action import NavigateToPose
from nav2_msgs.srv import LoadMap
from config import SETTINGS, SOURCE_PATH, UI_DIRECTORY, shell_source_workspace, robot_command, workspace_setup_error
from map_utils import get_current_map_path, get_current_map_name, update_map_files, load_map_yaml
from waypoint_store import load_waypoint_file, resolve_waypoint, save_waypoint_file, deletion_reason, route_references
from waypoint_dialogs import DestinationDialog, WaypointPickerDialog, NewWaypointDialog, PathManagerDialog, NewPathDialog, DIALOG_STYLE
from waypoint_map_widget import MapWidget
from conversation_panel import ConversationPanel, normalize_name
from startup_style import STARTUP_STYLESHEET, startup_text, repolish
from startup_icons import startup_icon
from ui_utils import confirm_dialog, setup_clock_timer, warning_dialog
from new_map_layout import NewMapUI
from load_map_dialog import LoadMapDialog
from mapping_process import MappingProcess, stop_previous_yumi_nav2
from yumi_connection_dialog_full_duplex import YumiConnectionDialog, YUMI_ACTIONS
from rviz_minimize import RvizMinimizeWidget, RvizConfig
from language_dialog import LanguageDialog
from language_config import get_language
from controller_dialog import (
    ControllerSelectorDialog,
    get_selected_controller_id,
    get_selected_controller_info,
    set_selected_controller_id,
)
from hindsight_lifecycle import HindsightLifecycle
from system_control import check_system_command_safety, execute_system_command, is_fast_path_command

# ── Global relocalization tuning constants ──────────────────────────────────
ANGULAR_SPEED        = 0.314
HALF_ROTATION_RAD    = math.pi
HALF_ROTATION_TIME   = HALF_ROTATION_RAD / ANGULAR_SPEED
RAMP_STEPS           = 5
RAMP_INTERVAL        = 0.05
GOOD_COV_THRESHOLD   = 0.10
ACCEPTABLE_COV       = 0.20
MAX_RETRIES          = 2
SPIN_TICK            = 0.05
COV_LOCK_TIMEOUT     = 15.0


class LocalizationWorker(QObject):
    log_signal      = pyqtSignal(str)
    finished_signal = pyqtSignal()

    def __init__(self):
        super().__init__()
        self._stop_event    = threading.Event()
        self._cov_lock      = threading.Lock()
        self._current_cov   = float('inf')
        self._best_cov      = float('inf')
        self._received_pose = threading.Event()

    def stop(self):
        self._stop_event.set()

    def _pose_callback(self, msg):
        cov = msg.pose.covariance
        total = cov[0] + cov[7] + cov[35]
        with self._cov_lock:
            self._current_cov = total
            if total < self._best_cov:
                self._best_cov = total
        self._received_pose.set()

    def _ramp_velocity(self, publisher, target_z: float):
        twist = Twist()
        for i in range(1, RAMP_STEPS + 1):
            if self._stop_event.is_set():
                break
            twist.angular.z = target_z * (i / RAMP_STEPS)
            publisher.publish(twist)
            time.sleep(RAMP_INTERVAL)

    def _stop_robot(self, publisher):
        self._ramp_velocity(publisher, 0.0)
        twist = Twist()
        twist.angular.z = 0.0
        publisher.publish(twist)

    def _spin_arc(self, publisher, node, arc_time: float, label: str):
        self._ramp_velocity(publisher, ANGULAR_SPEED)
        twist = Twist()
        twist.angular.z = ANGULAR_SPEED
        elapsed    = 0.0
        arc_best   = float('inf')
        tick_count = max(1, int(arc_time / SPIN_TICK))

        for i in range(tick_count):
            if self._stop_event.is_set():
                self.log_signal.emit(f"[{label}] Đã yêu cầu dừng — hủy quay")
                break
            publisher.publish(twist)
            rclpy.spin_once(node, timeout_sec=SPIN_TICK)
            elapsed += SPIN_TICK
            with self._cov_lock:
                cov = self._current_cov
            if cov < arc_best:
                arc_best = cov
            progress = int(elapsed / arc_time * 100)
            if i > 0 and i % int(tick_count / 5 or 1) == 0:
                self.log_signal.emit(
                    f"[{label}] {progress}% — σ2={cov:.4f}, best={arc_best:.4f}"
                )
            if cov < GOOD_COV_THRESHOLD:
                self.log_signal.emit(
                    f"[{label}] Đạt ngưỡng sớm ở {elapsed:.1f}s — σ2={cov:.4f}"
                )
                break
        return elapsed, arc_best

    def run(self):
        if not rclpy.ok():
            try:
                rclpy.init()
            except Exception:
                pass
        node = Node('localization_worker')
        cmd_vel_pub        = node.create_publisher(Twist, '/cmd_vel_sources/localization', 10)
        _pose_sub          = node.create_subscription(
            PoseWithCovarianceStamped, SETTINGS['pose_topic'],
            self._pose_callback, 10
        )
        global_loc_client  = node.create_client(Empty, '/reinitialize_global_localization')
        clear_local_client = node.create_client(Empty, '/local_costmap/clear_entirely_local_costmap')
        try:
            self._run_sequence(node, cmd_vel_pub, global_loc_client, clear_local_client)
        except Exception as exc:
            self.log_signal.emit(f"[ERROR] Định vị lại thất bại: {exc}")
            self._stop_robot(cmd_vel_pub)
        finally:
            node.destroy_node()
            self.finished_signal.emit()

    def _run_sequence(self, node, cmd_vel_pub, global_loc_client, clear_local_client):
        self.log_signal.emit("Đang chờ dịch vụ /reinitialize_global_localization...")
        if not global_loc_client.wait_for_service(timeout_sec=10.0):
            self.log_signal.emit("[ERROR] Không thấy dịch vụ reinitialize — hủy định vị lại")
            return
        self.log_signal.emit("Gọi /reinitialize_global_localization")
        global_loc_client.call_async(Empty.Request())
        rclpy.spin_once(node, timeout_sec=1.0)
        self.log_signal.emit(f"Chờ tối đa {COV_LOCK_TIMEOUT}s cho pose AMCL đầu tiên...")
        deadline = time.monotonic() + COV_LOCK_TIMEOUT
        while not self._received_pose.is_set() and not self._stop_event.is_set():
            rclpy.spin_once(node, timeout_sec=0.2)
            if time.monotonic() > deadline:
                self.log_signal.emit("[ERROR] Không nhận được pose AMCL — hủy định vị lại")
                return
        if self._stop_event.is_set():
            return

        for attempt in range(1, MAX_RETRIES + 2):
            if self._stop_event.is_set():
                break
            with self._cov_lock:
                pre_cov = self._current_cov
            if pre_cov < GOOD_COV_THRESHOLD:
                self.log_signal.emit(f"Sai số đã tốt (σ2={pre_cov:.4f}) — bỏ qua quay vòng {attempt}")
                break
            self.log_signal.emit(f"── Quay định vị lần {attempt}/{MAX_RETRIES + 1} (σ2={pre_cov:.4f}) ──")
            t1, best_1 = self._spin_arc(cmd_vel_pub, node, HALF_ROTATION_TIME, f"R{attempt} 180° đầu")
            self.log_signal.emit(f"Xong 180° đầu ({t1:.1f}s) — best σ2={best_1:.4f}")
            with self._cov_lock:
                mid_cov = self._current_cov
            if mid_cov < GOOD_COV_THRESHOLD:
                self.log_signal.emit("Đã định vị tốt sau nửa vòng đầu — dừng quay")
                break
            t2, best_2 = self._spin_arc(cmd_vel_pub, node, HALF_ROTATION_TIME, f"R{attempt} 180° sau")
            self.log_signal.emit(f"Xong 180° sau ({t2:.1f}s) — best σ2={best_2:.4f}")
            with self._cov_lock:
                post_cov = self._best_cov
            if post_cov < ACCEPTABLE_COV:
                self.log_signal.emit("Đã đạt độ chính xác chấp nhận được")
                break
            elif attempt <= MAX_RETRIES:
                self.log_signal.emit(f"σ2={post_cov:.4f} vẫn cao — thử lại ({attempt}/{MAX_RETRIES})...")
            else:
                self.log_signal.emit(f"[WARN] Hết số lần thử — best σ2={post_cov:.4f}")

        self._stop_robot(cmd_vel_pub)
        if clear_local_client.wait_for_service(timeout_sec=2.0):
            clear_local_client.call_async(Empty.Request())
            self.log_signal.emit("Đã xóa local costmap")
        rclpy.spin_once(node, timeout_sec=1.0)
        with self._cov_lock:
            final_cov = self._best_cov
        self.log_signal.emit(f"Hoàn tất định vị lại — best σ2={final_cov:.4f}")

QUICK_SLOT_WORDS = {
    1: 'một', 2: 'hai', 3: 'ba', 4: 'bốn', 5: 'năm',
    6: 'sáu', 7: 'bảy', 8: 'tám', 9: 'chín', 10: 'mười',
}
QUICK_SLOT_WORD_TO_NUM = {normalize_name(word): str(slot) for slot, word in QUICK_SLOT_WORDS.items()}

class RobotUI(QMainWindow):
    learning_status = pyqtSignal(str, str)
    _system_step_finished = pyqtSignal(int, bool, str)
    _standalone_system_finished = pyqtSignal(bool, str)

    def __init__(self):
        super().__init__()
        self._closing = False
        self._closed = False
        self.hindsight = HindsightLifecycle(changed=self.learning_status.emit)
        self.learning_status.connect(self._update_learning_status)
        self._system_step_finished.connect(self._on_system_step_finished)
        self._standalone_system_finished.connect(self._on_standalone_system_finished)
        QApplication.instance().aboutToQuit.connect(self.hindsight.stop)
        self.localization_worker = None
        self.localization_thread = None
        self._learning_state = 'checking'
        self._learning_error = ''
        self._latest_pose = None
        self._latest_amcl_msg = None
        self._last_nav_origin = None
        self._last_pose_file = str(UI_DIRECTORY / 'last_robot_pose.json')
        self._last_pose_save_time = 0.0
        self._allow_pose_save = False
        self._nav_goal_handle = None
        self._nav_pending = self._nav_cancel_requested = False
        self._navigation_generation = 0
        self._waypoint_queue = []
        self._waypoints_file = str(UI_DIRECTORY / 'waypoints.json')
        self._waypoints = self._load_waypoints()
        self._stm32_last_msg_time = self._front_lidar_last_msg_time = self._rear_lidar_last_msg_time = None
        self.prev_stm32_status = self.prev_lidar_status = self.prev_lidar_rear_status = None
        self._nav_process = self._rviz_process = None
        self._stop_requested = False
        self._cancel_all_future = None
        self._cancel_all_ok = False
        self._arbiter = None
        self._arbiter_stamp = 0.0
        self._docking = None            # cột Docking, tạo khi mở tab lần đầu
        self._ros_node = Node('robot_ui_node')
        self._initialpose_pub = self._ros_node.create_publisher(PoseWithCovarianceStamped, '/initialpose', 10)
        self._nav_client = ActionClient(self._ros_node, NavigateToPose, SETTINGS['navigate_action'])
        self._cancel_all = self._ros_node.create_client(CancelGoal, SETTINGS['navigate_action'] + '/_action/cancel_goal')
        self._dock_cancel = self._ros_node.create_client(Trigger, '/dock/cancel')
        self._map_parameters = AsyncParameterClient(self._ros_node, SETTINGS['map_server_node'])
        self._map_loader = self._ros_node.create_client(LoadMap, SETTINGS['load_map_service'])
        self._map_query = None
        self._map_loading = False
        self._yumi_connection_dialog = None
        self._mission_steps = []
        self._active_mission_step = None
        self._mission_generation = 0
        self._selected_quick_slot = None
        self._quick_slot_buttons = {}
        self._map_query_time = 0.0
        self._map_parameter_path = None
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         reliability=ReliabilityPolicy.RELIABLE)
        self._ros_node.create_subscription(PoseWithCovarianceStamped, SETTINGS['pose_topic'], self._amcl_callback, qos)
        self._ros_node.create_subscription(Odometry, SETTINGS['odom_topic'], self._stm32_odom_callback, qos_profile_sensor_data)
        for side, key in (('front','front_scan_topic'), ('rear','rear_scan_topic')):
            self._ros_node.create_subscription(LaserScan, SETTINGS[key], lambda msg, side=side: self._lidar_callback(side), qos_profile_sensor_data)
        self._ros_node.create_subscription(String, SETTINGS['arbiter_state_topic'], self._arbiter_callback, 1)
        self.init_ui()
        self._conversation._correction_memory.startup_wait = self.hindsight.wait_until_ready
        self.hindsight.start()
        self.update_language_ui()
        self._reestimate_pulse_timer = QTimer(self)
        self._reestimate_pulse_timer.timeout.connect(self._pulse_reestimate)
        self._pulse_state = False
        self._ros_spin_timer = QTimer(self)
        self._ros_spin_timer.timeout.connect(self._spin)
        self._ros_spin_timer.start(30)
        self.status_timer = QTimer(self)
        self.status_timer.timeout.connect(self.update_status)
        self.status_timer.start(500)
        self.clock_timer = setup_clock_timer(self.clock_label)

    def init_ui(self):
        self.setWindowTitle('Bảng điều khiển robot')
        self.setWindowFlag(Qt.WindowType.FramelessWindowHint, True)
        self.resize(1920, 1080)
        self.setStyleSheet(DIALOG_STYLE + STARTUP_STYLESHEET)
        central = QWidget()
        central.setObjectName('startup-root')
        self._dashboard = central
        self.setCentralWidget(central)
        layout = QHBoxLayout(central)
        layout.setContentsMargins(0,0,0,0)
        sidebar = self._sidebar = QWidget()
        sidebar.setObjectName('left-panel')
        sidebar.setFixedWidth(268)
        menu = QVBoxLayout(sidebar)
        menu.setContentsMargins(14, 14, 14, 12)
        menu.setSpacing(4)
        brand = QLabel('YUMI ROBOT')
        brand.setObjectName('wordmark')
        menu.addWidget(brand)
        self._overview_tab = QPushButton('Tổng quan')
        self._overview_tab.setObjectName('tab-btn')
        self._overview_tab.setMinimumHeight(44)
        self._overview_tab.clicked.connect(lambda: self._show_tab(docking=False))
        menu.addWidget(self._overview_tab)
        for attr, text, icon, callback in [
                ('btn_waypoints', 'Địa điểm và lộ trình', 'waypoints', self.open_destination_dialog),
                ('btn_load_map', 'Tải bản đồ', 'load_map', self.load_map),
                ('btn_new_map', 'Tạo bản đồ', 'new_map', self.start_new_map),
                ('btn_yumi_connection', 'Giao tiếp với Yumi', 'wifi', self.open_yumi_connection),
                ('btn_nav2_start', 'Bật Nav2 và RViz', 'nav2', self.start_nav2),
                ('btn_nav2_stop', 'Tắt Nav2 và RViz', 'nav2', self.stop_nav2),
                ('btn_reestimate', 'Định vị lại', 'reestimate', self.start_reestimate),
                ('btn_language', 'Ngôn ngữ', 'language', self.open_language_dialog)]:
            button = QPushButton(text)
            button.setObjectName('mode-btn')
            button.setMinimumHeight(42)
            button.setIcon(startup_icon(icon))
            button.setIconSize(QSize(20, 20))
            button.clicked.connect(callback)
            setattr(self, attr, button)
            menu.addWidget(button)
        self._docking_tab = QPushButton('Docking')
        self._docking_tab.setObjectName('tab-btn')
        self._docking_tab.setMinimumHeight(44)
        self._docking_tab.setIconSize(QSize(20, 20))
        self._docking_tab.clicked.connect(self.open_docking)
        menu.addWidget(self._docking_tab)
        self.btn_dev = QPushButton('Developer')
        self.btn_dev.setObjectName('mode-btn')
        self.btn_dev.setMinimumHeight(42)
        self.btn_dev.setIcon(startup_icon('developer'))
        self.btn_dev.setIconSize(QSize(20, 20))
        self.btn_dev.clicked.connect(self.open_developer_mode)
        menu.addWidget(self.btn_dev)
        menu.addStretch()
        self._safety_card = QFrame()
        self._safety_card.setObjectName('safety-card')
        self._safety_card.setProperty('state', 'ready')
        safety_layout = QVBoxLayout(self._safety_card)
        safety_layout.setContentsMargins(12, 10, 12, 12)
        safety_layout.setSpacing(7)
        self._safety_title_label = QLabel('⚠  AN TOÀN DI CHUYỂN')
        self._safety_title_label.setObjectName('safety-title')
        self._safety_title_label.setAlignment(Qt.AlignmentFlag.AlignCenter)
        safety_layout.addWidget(self._safety_title_label)
        self._safety_desc_label = QLabel('Dừng khẩn cấp hoặc mở khóa chạy lại robot')
        self._safety_desc_label.setObjectName('safety-desc')
        self._safety_desc_label.setWordWrap(True)
        self._safety_desc_label.setAlignment(Qt.AlignmentFlag.AlignCenter)
        safety_layout.addWidget(self._safety_desc_label)
        self._safety_badge_label = QLabel('● Sẵn sàng di chuyển')
        self._safety_badge_label.setObjectName('safety-badge')
        self._safety_badge_label.setProperty('state', 'ready')
        self._safety_badge_label.setAlignment(Qt.AlignmentFlag.AlignCenter)
        safety_layout.addWidget(self._safety_badge_label)
        self.stop_button = QPushButton('■  DỪNG ROBOT')
        self.stop_button.setObjectName('interrupt-btn')
        self.stop_button.setMinimumHeight(58)
        self.stop_button.clicked.connect(self.stop_robot)
        safety_layout.addWidget(self.stop_button)
        self.resume_button = QPushButton('Cho phép chạy lại')
        self.resume_button.setObjectName('resume-btn')
        self.resume_button.setProperty('state', 'ready')
        self.resume_button.setMinimumHeight(46)
        self.resume_button.clicked.connect(self.resume_robot)
        safety_layout.addWidget(self.resume_button)
        menu.addWidget(self._safety_card)
        menu.addSpacing(6)
        self._hint_label = QLabel('Đặt vị trí ban đầu của robot trong RViz.')
        self._hint_label.setWordWrap(True)
        menu.addWidget(self._hint_label)
        self.exit_button = QPushButton('Thoát')
        self.exit_button.setObjectName('mode-btn')
        self.exit_button.setMinimumHeight(44)
        self.exit_button.clicked.connect(self.close)
        menu.addWidget(self.exit_button)
        layout.addWidget(sidebar)
        right = QWidget()
        right.setObjectName('content-panel')
        body = QVBoxLayout(right)
        body.setContentsMargins(24,18,24,18)
        header = QHBoxLayout()
        self.header_title_label = QLabel('Bảng điều khiển robot')
        self.header_title_label.setObjectName('header-title')
        header.addWidget(self.header_title_label, 1)
        self.btn_map = QPushButton('Bản đồ')
        self.btn_map.setObjectName('map-toggle')
        self.btn_map.setMinimumSize(118, 46)
        self.btn_map.setIcon(startup_icon('load_map'))
        self.btn_map.clicked.connect(self.toggle_map_window)
        header.addWidget(self.btn_map)
        self.clock_label = QLabel()
        self.clock_label.setObjectName('clock')
        header.addWidget(self.clock_label)
        body.addLayout(header)
        cards = QHBoxLayout()
        self.stm32_card = self._make_status_card('STM32')
        self.front_lidar_card = self._make_status_card('front')
        self.rear_lidar_card = self._make_status_card('rear')
        self.learning_card = self._make_status_card('learning')
        self.learning_toggle = QPushButton('Bật')
        self.learning_toggle.setObjectName('learning-toggle')
        self.learning_toggle.setMinimumSize(60, 40)
        self.learning_toggle.clicked.connect(self._toggle_learning)
        self.learning_card['widget'].layout().addWidget(self.learning_toggle)
        for card in (self.stm32_card, self.front_lidar_card, self.rear_lidar_card, self.learning_card):
            cards.addWidget(card['widget'], 1)
        body.addLayout(cards)
        nav_bar = QHBoxLayout()
        self.navigation_label = QLabel('Điều hướng: chưa khởi động')
        nav_bar.addWidget(self.navigation_label, 1)
        switch_box = QWidget()
        switch_box.setObjectName('view-switch')
        switch_layout = QHBoxLayout(switch_box)
        switch_layout.setContentsMargins(4, 4, 4, 4)
        switch_layout.setSpacing(4)
        self._view_switch_group = QButtonGroup(self)
        self._view_switch_group.setExclusive(True)
        self._chat_tab_btn = QPushButton('Hội thoại')
        self._chat_tab_btn.setObjectName('switch-btn')
        self._chat_tab_btn.setCheckable(True)
        self._chat_tab_btn.setChecked(True)
        self._chat_tab_btn.clicked.connect(lambda: self._show_main_view('chat'))
        self._rviz_tab_btn = QPushButton('RViz')
        self._rviz_tab_btn.setObjectName('switch-btn')
        self._rviz_tab_btn.setCheckable(True)
        self._rviz_tab_btn.clicked.connect(lambda: self._show_main_view('rviz'))
        for btn in (self._chat_tab_btn, self._rviz_tab_btn):
            self._view_switch_group.addButton(btn)
            switch_layout.addWidget(btn)
        nav_bar.addWidget(switch_box)
        body.addLayout(nav_bar)

        self._main_stack = QStackedWidget()
        self._conversation = ConversationPanel(
            self._handle_conversation_command,
            self,
            context_provider=self._conversation_context,
        )
        self._main_stack.addWidget(self._conversation)

        self._rviz_stack = QStackedWidget()
        self._rviz_placeholder = QWidget()
        self._rviz_placeholder.setObjectName('rviz-placeholder')
        placeholder_layout = QVBoxLayout(self._rviz_placeholder)
        self._rviz_placeholder_label = QLabel("Nav2 chưa bật")
        self._rviz_placeholder_label.setObjectName('rviz-placeholder-label')
        self._rviz_placeholder_label.setAlignment(Qt.AlignmentFlag.AlignCenter)
        placeholder_layout.addWidget(self._rviz_placeholder_label)
        self._rviz_stack.addWidget(self._rviz_placeholder)

        self._rviz_view = RvizMinimizeWidget(
            config=RvizConfig.from_robot_config(SETTINGS),
            ros_node=self._ros_node,
            on_log=self.log,
            parent=self,
        )
        self._rviz_stack.addWidget(self._rviz_view)
        self._update_rviz_visibility()
        self._main_stack.addWidget(self._rviz_stack)
        self._main_stack.setCurrentWidget(self._conversation)
        body.addWidget(self._main_stack, 1)
        self.log_box = QTextEdit()
        self.log_box.setReadOnly(True)
        self.log_box.setMaximumHeight(120)
        self.log_box.document().setMaximumBlockCount(250)
        body.addWidget(self.log_box)
        layout.addWidget(right,1)
        self._quick_panel = self._build_quick_access_panel()
        layout.addWidget(self._quick_panel)
        self._refresh_quick_slots()
        self._show_tab(docking=False)

    def _build_quick_access_panel(self):
        panel = QWidget()
        panel.setObjectName('quick-panel')
        panel.setFixedWidth(324)
        col = QVBoxLayout(panel)
        col.setContentsMargins(16, 20, 16, 16)
        col.setSpacing(12)

        self._quick_title_label = QLabel('Điểm nhanh')
        self._quick_title_label.setObjectName('quick-title')
        col.addWidget(self._quick_title_label)

        self._quick_status_label = QLabel('Chọn một số (1–10) để thao tác.')
        self._quick_status_label.setObjectName('quick-status')
        self._quick_status_label.setWordWrap(True)
        col.addWidget(self._quick_status_label)

        legend = QHBoxLayout()
        legend.setSpacing(6)
        self._quick_legend_labels = {}
        for key, text, obj_name in (('quick_empty', 'Trống', 'quick-legend-empty'),
                                    ('quick_saved', 'Đã lưu', 'quick-legend-saved'),
                                    ('quick_selected', 'Đang chọn', 'quick-legend-selected')):
            chip = QLabel(text)
            chip.setObjectName(obj_name)
            chip.setAlignment(Qt.AlignmentFlag.AlignCenter)
            legend.addWidget(chip, 1)
            self._quick_legend_labels[key] = chip
        col.addLayout(legend)

        grid = QGridLayout()
        grid.setSpacing(10)
        self._quick_slot_buttons = {}
        for slot in range(1, 11):
            btn = QPushButton(str(slot))
            btn.setObjectName('quick-slot-btn')
            btn.setProperty('saved', 'false')
            btn.setProperty('selected', 'false')
            btn.clicked.connect(lambda _=False, s=slot: self._select_quick_slot(s))
            grid.addWidget(btn, (slot - 1) // 2, (slot - 1) % 2)
            self._quick_slot_buttons[slot] = btn
        col.addLayout(grid)

        col.addStretch(1)

        action_row = QHBoxLayout()
        action_row.setSpacing(8)
        self._quick_save_btn = QPushButton('Lưu')
        self._quick_save_btn.setObjectName('quick-save-btn')
        self._quick_save_btn.clicked.connect(self._save_quick_slot)
        self._quick_delete_btn = QPushButton('Xóa')
        self._quick_delete_btn.setObjectName('quick-delete-btn')
        self._quick_delete_btn.clicked.connect(self._delete_quick_slot)
        action_row.addWidget(self._quick_save_btn, 1)
        action_row.addWidget(self._quick_delete_btn, 1)
        col.addLayout(action_row)

        self._quick_run_btn = QPushButton('Chạy')
        self._quick_run_btn.setObjectName('quick-run-btn')
        self._quick_run_btn.clicked.connect(self._run_quick_slot)
        col.addWidget(self._quick_run_btn)
        return panel

    @staticmethod
    def _quick_slot_key(slot, map_name):
        return f'quick:{map_name}:{slot}'

    @staticmethod
    def _quick_slot_aliases(slot):
        word = QUICK_SLOT_WORDS[slot]
        return [
            str(slot), word,
            f'số {slot}', f'số {word}',
            f'điểm {slot}', f'điểm {word}',
            f'vị trí {slot}', f'vị trí {word}',
            f'nút {slot}', f'nút {word}',
        ]

    def _find_quick_slot_key(self, waypoints, slot, map_name):
        if not map_name:
            return None
        preferred = self._quick_slot_key(slot, map_name)
        if preferred in waypoints and waypoints[preferred].get('map_name') == map_name:
            return preferred
        for key, item in waypoints.items():
            if item.get('map_name') == map_name and item.get('quick_slot') == slot:
                return key
        return None

    def _select_quick_slot(self, slot):
        self._selected_quick_slot = slot
        self._refresh_quick_slots()

    def _refresh_quick_slots(self, reload_disk=False):
        if not self._quick_slot_buttons:
            return
        if reload_disk:
            try:
                self._waypoints, _ = load_waypoint_file(self._waypoints_file)
            except Exception as exc:
                self.log(f'Lỗi đọc waypoints.json: {exc}')
        current_map = get_current_map_name()
        for slot, btn in self._quick_slot_buttons.items():
            saved = 'true' if self._find_quick_slot_key(self._waypoints, slot, current_map) else 'false'
            selected = 'true' if self._selected_quick_slot == slot else 'false'
            changed = False
            if btn.property('saved') != saved:
                btn.setProperty('saved', saved)
                changed = True
            if btn.property('selected') != selected:
                btn.setProperty('selected', selected)
                changed = True
            if changed:
                repolish(btn)
        if self._selected_quick_slot is None:
            self._quick_status_label.setText('Chọn một số (1–10) để thao tác.')
        else:
            slot = self._selected_quick_slot
            has_pose = self._find_quick_slot_key(self._waypoints, slot, current_map) is not None
            state_text = 'Đã lưu' if has_pose else 'Trống'
            self._quick_status_label.setText(f'Đang chọn: Điểm {slot} ({state_text})')

    def _save_quick_slot(self):
        slot = self._selected_quick_slot
        if slot is None:
            warning_dialog(self, 'Chưa chọn vị trí', 'Hãy chọn một nút từ 1 đến 10 trước khi lưu.')
            return
        current_map = get_current_map_name()
        if not current_map:
            warning_dialog(self, 'Chưa có bản đồ', 'Hãy tải bản đồ trước khi lưu điểm nhanh.')
            return
        try:
            data, snapshot = load_waypoint_file(self._waypoints_file)
        except (OSError, ValueError, UnicodeError) as exc:
            warning_dialog(self, 'Không thể đọc dữ liệu', str(exc))
            return
        if self._find_quick_slot_key(data, slot, current_map) is not None:
            warning_dialog(
                self, 'Vị trí đã có địa chỉ',
                f'Điểm {slot} đã được lưu địa chỉ. Hãy xóa địa chỉ cũ trước khi lưu mới.'
            )
            self._waypoints = data
            self._refresh_quick_slots()
            return
        if self._latest_pose is None:
            warning_dialog(
                self, 'Chưa có vị trí',
                'Robot chưa có vị trí AMCL. Hãy định vị robot trước khi lưu điểm nhanh.'
            )
            return
        pose = self._latest_pose
        key = self._quick_slot_key(slot, current_map)
        data[key] = {
            'id': str(uuid.uuid4()),
            'display_name': f'Điểm {slot}',
            'aliases': self._quick_slot_aliases(slot),
            'quick_slot': slot,
            'deletable': True,
            'map_name': current_map,
            'x': pose.position.x, 'y': pose.position.y, 'z': pose.position.z,
            'qx': pose.orientation.x, 'qy': pose.orientation.y,
            'qz': pose.orientation.z, 'qw': pose.orientation.w,
        }
        try:
            self._waypoints, _ = save_waypoint_file(self._waypoints_file, data, snapshot)
        except (OSError, ValueError, UnicodeError) as exc:
            warning_dialog(self, 'Không thể lưu điểm nhanh', str(exc))
            return
        self._refresh_quick_slots()
        self._refresh_map_window()
        self.log(f'Đã lưu vị trí hiện tại vào Điểm {slot}.')

    def _delete_quick_slot(self):
        slot = self._selected_quick_slot
        if slot is None:
            warning_dialog(self, 'Chưa chọn vị trí', 'Hãy chọn một nút từ 1 đến 10 trước khi xóa.')
            return
        self._refresh_quick_slots(reload_disk=True)
        key = self._find_quick_slot_key(self._waypoints, slot, get_current_map_name())
        if key is None:
            warning_dialog(self, 'Vị trí đang trống', f'Điểm {slot} chưa có địa chỉ để xóa.')
            return
        if self.delete_waypoint(key):
            self._refresh_quick_slots()
            self.log(f'Đã xóa địa chỉ ở Điểm {slot}.')

    def _run_quick_slot(self):
        slot = self._selected_quick_slot
        if slot is None:
            warning_dialog(self, 'Chưa chọn vị trí', 'Hãy chọn một nút từ 1 đến 10 trước khi chạy.')
            return
        self._refresh_quick_slots(reload_disk=True)
        key = self._find_quick_slot_key(self._waypoints, slot, get_current_map_name())
        if key is None:
            warning_dialog(self, 'Vị trí đang trống', f'Điểm {slot} chưa có địa chỉ. Hãy lưu trước khi chạy.')
            return
        self._run_waypoint_sequence([key])

    def _is_nav2_active(self):
        nav_running = self._nav_process is not None and self._nav_process.poll() is None
        return (nav_running or self._nav_client.server_is_ready()
                or self._map_parameters.services_are_ready())

    def _update_rviz_visibility(self):
        if not hasattr(self, '_rviz_stack'):
            return
        target = self._rviz_view if self._is_nav2_active() else self._rviz_placeholder
        if self._rviz_stack.currentWidget() is not target:
            self._rviz_stack.setCurrentWidget(target)

    def _show_main_view(self, view_name):
        if view_name == 'rviz':
            self._update_rviz_visibility()
            self._main_stack.setCurrentWidget(self._rviz_stack)
            if not self._rviz_tab_btn.isChecked():
                self._rviz_tab_btn.setChecked(True)
        else:
            self._main_stack.setCurrentWidget(self._conversation)
            if not self._chat_tab_btn.isChecked():
                self._chat_tab_btn.setChecked(True)

    # ---------- tab Docking ----------
    def open_docking(self):
        if self._docking is None:
            try:
                # Nạp ở đây chứ không ở đầu file: gói docking có hỏng thì giao diện robot vẫn mở được.
                from docking_panel import DockingPanel
                self._docking = DockingPanel(self._dashboard, self.log, get_current_map_name,
                                             self._docking_refusal, lambda: self._stop_requested)
            except Exception as exc:
                hint = ' Hãy source setup_yumi.bash rồi mở lại giao diện.' if isinstance(exc, ImportError) else ''
                self.log(f'Không mở được tab Docking: {exc}.{hint}')
                return
            self._docking.predock_changed.connect(self._rviz_view.canvas.set_predock)
            self._dashboard.layout().addWidget(self._docking)
        self._show_main_view('rviz')
        self._show_tab(docking=True)

    def _show_tab(self, docking):
        """Cột bên phải là Docking hoặc Điểm nhanh, phần còn lại của giao diện dùng chung."""
        # Ẩn cột cũ trước rồi mới hiện cột mới: hai cột cùng hiện thì cửa sổ rộng hơn màn hình.
        if docking:
            self._quick_panel.hide()
            self._docking.set_open(True)
        else:
            if self._docking is not None:
                self._docking.set_open(False)
            self._quick_panel.show()
        for tab, active in ((self._overview_tab, not docking), (self._docking_tab, docking)):
            tab.setProperty('active', active)
            repolish(tab)
        self._docking_tab.setIcon(startup_icon('docking', 'white' if docking else '#21409a'))

    def _docking_refusal(self):
        """Lý do chưa được bấm DOCK, rỗng nếu được."""
        if self._stop_requested:
            return 'đang DỪNG, hãy bấm Cho phép chạy lại trước.'
        if (self._navigation_busy() or self._mission_busy()
                or (self._arbiter and self._arbiter.get('navigation_busy'))):
            return 'robot đang chạy hành trình khác, hãy bấm DỪNG trước.'
        return self._nav_precheck_error() or ''

    def _docking_busy(self):
        return self._docking is not None and self._docking.busy

    def _cancel_docking(self):
        """Đoạn lùi vào dock không do Nav2 lái nên hủy mục tiêu Nav2 không dừng được xe."""
        if self._docking is not None:
            self._docking.halt()
        if self._dock_cancel.service_is_ready():
            self._dock_cancel.call_async(Trigger.Request())

    def keyPressEvent(self, event):
        if self._docking is None or not self._docking.isVisible() or not self._docking.key(event, True):
            super().keyPressEvent(event)

    def keyReleaseEvent(self, event):
        if self._docking is None or not self._docking.key(event, False):
            super().keyReleaseEvent(event)

    def _spin(self):
        # Mỗi lần gọi chỉ xử lý một bản tin mà mỗi giây có hơn 300 bản tin tới: gọi ít thì xe vẽ trên bản đồ trễ vài giây.
        for _ in range(15):
            if self._closing or self._closed or not rclpy.ok():
                return
            rclpy.spin_once(self._ros_node, timeout_sec=0)


    def log(self, message):
        text = str(message)
        print(text)
        if hasattr(self, 'log_box'):
            cursor = self.log_box.textCursor()
            cursor.movePosition(QTextCursor.MoveOperation.End)
            if not self.log_box.document().isEmpty():
                cursor.insertText('\n')
            cursor.insertText(text)
            self.log_box.setTextCursor(cursor)
            self.log_box.ensureCursorVisible()

    def _detect_stm32_iface(self):
        env_iface = os.environ.get('STM32_IFACE')
        if env_iface:
            return env_iface
        try:
            result = subprocess.run(
                ['ip', '-o', '-4', 'addr', 'show'],
                capture_output=True, text=True, timeout=1.0, check=False,
            )
            for line in result.stdout.splitlines():
                parts = line.split()
                if len(parts) >= 4 and parts[3].startswith('192.168.4.'):
                    return parts[1]
        except Exception:
            pass
        return 'enx34298f6002e3'

    def show_stm32_diagnostics(self):
        stm32_ip = os.environ.get('STM32_IP', '192.168.4.50')
        stm32_iface = self._detect_stm32_iface()
        now = time.monotonic()

        if self._stm32_last_msg_time is None:
            odom_age = None
            odom_ok = False
        else:
            odom_age = now - self._stm32_last_msg_time
            odom_ok = odom_age < 3.0

        agent_port_ok = False
        try:
            result = subprocess.run(['ss', '-lun'], capture_output=True, text=True, timeout=1.0)
            agent_port_ok = ':8888' in result.stdout
        except Exception:
            pass

        service_state = 'Không đọc được trạng thái'
        try:
            result = subprocess.run(
                ['systemctl', 'show', 'microros_agent.service',
                 '--property=ActiveState,SubState,Result'],
                capture_output=True, text=True, timeout=1.0,
            )
            if result.returncode == 0:
                values = dict(line.split('=', 1) for line in result.stdout.splitlines() if '=' in line)
                service_state = '/'.join(values.get(key, '?') for key in ('ActiveState', 'SubState', 'Result'))
        except (OSError, subprocess.TimeoutExpired):
            pass

        agent_process_ok = False
        try:
            result = subprocess.run(['pgrep', '-af', 'micro_ros_agent'], capture_output=True, text=True, timeout=1.0)
            agent_process_ok = result.returncode == 0 and 'micro_ros_agent' in result.stdout
        except Exception:
            pass

        ethernet_carrier_ok = False
        try:
            with open(f'/sys/class/net/{stm32_iface}/carrier', 'r', encoding='utf-8') as f:
                ethernet_carrier_ok = f.read().strip() == '1'
        except Exception:
            pass

        stm32_ping_ok = False
        try:
            result = subprocess.run(
                ['ping', '-I', stm32_iface, '-c', '1', '-W', '1', stm32_ip],
                stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, timeout=2.0,
            )
            stm32_ping_ok = result.returncode == 0
        except Exception:
            pass

        try:
            publisher_count = self._ros_node.count_publishers(SETTINGS['odom_topic'])
        except Exception:
            publisher_count = 0

        stm32_node_ok = False
        try:
            stm32_node_ok = 'stm32_odom_node' in self._ros_node.get_node_names()
        except Exception:
            pass

        if odom_ok:
            diagnosis = 'STM32 đang hoạt động bình thường.'
        elif not agent_process_ok:
            diagnosis = (
                f'micro-ROS Agent không chạy.\n\nService: {service_state}.\n'
                'Kiểm tra trạng thái service và địa chỉ IP Ethernet của mini PC.'
            )
        elif not agent_port_ok:
            diagnosis = 'micro-ROS Agent có process nhưng UDP port 8888 không hoạt động.'
        elif not ethernet_carrier_ok:
            diagnosis = (
                'Không có Ethernet physical link tới STM32.\n\n'
                '• Kiểm tra cáp Ethernet\n• Kiểm tra USB Ethernet adapter\n• Kiểm tra nguồn STM32'
            )
        elif not stm32_ping_ok:
            diagnosis = 'Ethernet physical link đang UP nhưng STM32 không trả lời ping.'
        elif publisher_count == 0:
            diagnosis = f'STM32 ping được nhưng ROS 2 chưa thấy publisher {SETTINGS["odom_topic"]}.'
        else:
            diagnosis = f'STM32 ping được và thấy publisher nhưng không nhận được dữ liệu {SETTINGS["odom_topic"]}.'

        odom_text = 'Chưa từng nhận dữ liệu' if odom_age is None else f'{odom_age:.2f} giây trước'
        detail = (
            f"{SETTINGS['odom_topic']}: {'OK' if odom_ok else 'MẤT'}\n"
            f"Lần cuối nhận: {odom_text}\n\n"
            f"Service Agent: {service_state}\n"
            f"micro-ROS process: {'OK' if agent_process_ok else 'DOWN'}\n"
            f"UDP :8888: {'OK' if agent_port_ok else 'DOWN'}\n"
            f"Ethernet {stm32_iface}: {'LINK UP' if ethernet_carrier_ok else 'LINK DOWN'}\n"
            f"STM32 {stm32_ip}: {'REACHABLE' if stm32_ping_ok else 'UNREACHABLE'}\n"
            f"stm32_odom_node: {'CÓ' if stm32_node_ok else 'KHÔNG'}\n"
            f"Publisher {SETTINGS['odom_topic']}: {publisher_count}\n\n"
            f"CHẨN ĐOÁN:\n{diagnosis}"
        )
        QMessageBox.information(self, 'Chẩn đoán kết nối STM32', detail)

    def _amcl_callback(self, msg):
        if msg.header.frame_id.lstrip('/') != SETTINGS['map_frame'].lstrip('/'):
            return
        self._latest_pose = msg.pose.pose
        self._latest_amcl_msg = msg
        if getattr(self, '_map_view', None) is not None:
            self._map_view.set_robot_pose(msg)
        if not self._allow_pose_save:
            return
        now = time.monotonic()
        if now - self._last_pose_save_time < 1.0:
            return
        self._last_pose_save_time = now
        self._save_last_robot_pose(msg)

    def _save_last_robot_pose(self, msg):
        try:
            pose = msg.pose.pose
            data = {
                'frame_id': 'map',
                'map_name': get_current_map_name(),
                'position': {
                    'x': float(pose.position.x),
                    'y': float(pose.position.y),
                    'z': float(pose.position.z),
                },
                'orientation': {
                    'x': float(pose.orientation.x),
                    'y': float(pose.orientation.y),
                    'z': float(pose.orientation.z),
                    'w': float(pose.orientation.w),
                },
                'covariance': [float(v) for v in msg.pose.covariance],
                'saved_at': time.time(),
            }
            temp_file = self._last_pose_file + '.tmp'
            with open(temp_file, 'w', encoding='utf-8') as f:
                json.dump(data, f, indent=4)
            os.replace(temp_file, self._last_pose_file)
        except Exception as exc:
            self.log(f'Lỗi lưu vị trí robot: {exc}')

    def _load_last_robot_pose(self):
        if not os.path.exists(self._last_pose_file):
            return None
        try:
            with open(self._last_pose_file, 'r', encoding='utf-8') as f:
                data = json.load(f)
            if data.get('frame_id') != 'map':
                return None
            saved_map = data.get('map_name')
            current_map = get_current_map_name()
            if saved_map and current_map and saved_map != current_map:
                self.log(f'Bỏ qua pose đã lưu vì khác bản đồ ({saved_map} != {current_map}).')
                return None
            covariance = data.get('covariance', [])
            if len(covariance) != 36:
                return None
            pos = data.get('position', {})
            ori = data.get('orientation', {})
            msg = PoseWithCovarianceStamped()
            msg.header.frame_id = 'map'
            msg.header.stamp = self._ros_node.get_clock().now().to_msg()
            msg.pose.pose.position.x = float(pos['x'])
            msg.pose.pose.position.y = float(pos['y'])
            msg.pose.pose.position.z = float(pos.get('z', 0.0))
            msg.pose.pose.orientation.x = float(ori['x'])
            msg.pose.pose.orientation.y = float(ori['y'])
            msg.pose.pose.orientation.z = float(ori['z'])
            msg.pose.pose.orientation.w = float(ori['w'])
            msg.pose.covariance = [float(v) for v in covariance]
            return msg
        except Exception as exc:
            self.log(f'Lỗi đọc vị trí robot đã lưu: {exc}')
            return None

    def restore_last_robot_pose(self, attempt=0):
        if self._closing or self._closed:
            return
        max_attempts = 80
        if self._initialpose_pub.get_subscription_count() == 0:
            if attempt < max_attempts:
                QTimer.singleShot(500, lambda: self.restore_last_robot_pose(attempt + 1))
            else:
                self.log('Không restore được vị trí: AMCL chưa sẵn sàng.')
                self._allow_pose_save = False
            return
        msg = self._load_last_robot_pose()
        if msg is None:
            QTimer.singleShot(3000, self._enable_pose_saving)
            return
        QTimer.singleShot(1500, lambda: self._execute_publish_pose(msg))

    def _execute_publish_pose(self, msg):
        if self._closing or self._closed:
            return
        self._initialpose_pub.publish(msg)
        self.log(f'Đã gửi vị trí cũ cho AMCL | x={msg.pose.pose.position.x:.3f}, y={msg.pose.pose.position.y:.3f}')
        QTimer.singleShot(300, lambda: (not self._closed) and self._initialpose_pub.publish(msg))
        QTimer.singleShot(600, lambda: (not self._closed) and self._initialpose_pub.publish(msg))
        QTimer.singleShot(2500, self._enable_pose_saving)

    def _enable_pose_saving(self):
        if not self._closing and not self._closed:
            self._allow_pose_save = True
            self.log('Đã bật tự động lưu vị trí robot.')

    def _toggle_learning(self):
        self.hindsight.set_enabled(self._learning_state != 'on')

    def _update_learning_status(self, state, error):
        self._learning_state, self._learning_error = state, error
        self._render_learning_status()

    def _render_learning_status(self):
        if not hasattr(self, 'learning_card'):
            return
        t = startup_text(get_language())
        state = self._learning_state
        card = self.learning_card
        text = t['learning_' + state]
        if self._learning_error:
            text += ' · ' + t['learning_error']
        card['name'].setText(t['learning'])
        card['state'].setText(text)
        card['state'].setToolTip(self._learning_error)
        card['widget'].setAccessibleName(t['learning'] + ': ' + text)
        style = 'online' if state == 'on' else 'offline' if state in ('off', 'error') else 'checking'
        if card['widget'].property('state') != style:
            card['widget'].setProperty('state', style)
            repolish(card['widget'])
        label = t['learning_disable'] if state == 'on' else t['learning_enable']
        self.learning_toggle.setText(label)
        self.learning_toggle.setEnabled(state in ('on', 'off', 'error'))

    def _pulse_reestimate(self):
        self._pulse_state = not self._pulse_state
        color = '#fcb525' if self._pulse_state else '#8fa3cc'
        self.btn_reestimate.setStyleSheet(
            f'QPushButton#mode-btn {{ border-left: 4px solid {color}; color: #fcb525; background-color: #1a3278; }}'
        )

    def start_reestimate(self):
        if self.prev_stm32_status is False:
            self.log('Không thể định vị lại: STM32 chưa kết nối.')
            return
        if not self._is_nav2_active():
            self.log('Hãy bật Nav2 trước khi định vị lại.')
            return
        if self._stop_requested or (self._arbiter and self._arbiter.get('emergency_stop')):
            self.log('Robot đang bị khóa dừng. Hãy nhấn Cho phép chạy lại trước.')
            return
        if self._navigation_busy() or self._docking_busy() or self._mission_busy():
            self.log('Hãy dừng hành trình hoặc docking trước khi định vị lại.')
            return
        if self.localization_thread and self.localization_thread.is_alive():
            self.log('Quá trình định vị lại đang chạy.')
            return
        self.log('Bắt đầu định vị toàn cục...')
        self._reestimate_pulse_timer.start(600)
        self.localization_worker = LocalizationWorker()
        self.localization_worker.log_signal.connect(self.log)
        self.localization_worker.finished_signal.connect(self.localization_finished)
        self.localization_thread = threading.Thread(target=self.localization_worker.run, daemon=True)
        self.localization_thread.start()

    def localization_finished(self):
        self._reestimate_pulse_timer.stop()
        self.btn_reestimate.setStyleSheet('')
        self.localization_thread = None
        self.localization_worker = None

    def toggle_map_window(self):
        window = getattr(self, '_map_window', None)
        if window is not None and window.isVisible():
            window.close()
            return
        if window is None:
            self._map_window = QDialog(self)
            self._map_window.setWindowTitle(startup_text(get_language())['map'])
            self._map_window.resize(900, 680)
            self._map_window.setStyleSheet(DIALOG_STYLE)
            QVBoxLayout(self._map_window)
        if self._refresh_map_window():
            self._map_window.show()
            self._map_window.raise_()
            self._map_window.activateWindow()

    def _refresh_map_window(self):
        window = getattr(self, '_map_window', None)
        if window is None:
            return True
        try:
            path = get_current_map_path()
            metadata = load_map_yaml(path)
            widget = MapWidget(os.path.join(os.path.dirname(path), metadata['image']), metadata)
            if widget.map_image.isNull():
                widget.deleteLater()
                raise ValueError('Không đọc được ảnh bản đồ.')
        except (OSError, KeyError, TypeError, ValueError, SyntaxError) as exc:
            window.hide()
            warning_dialog(self, 'Không thể mở bản đồ', str(exc))
            return False
        old = getattr(self, '_map_view', None)
        if old is not None:
            window.layout().removeWidget(old)
            old.deleteLater()
        self._map_view = widget
        self._waypoints = self._load_waypoints()
        widget.set_waypoints({k: v for k, v in self._waypoints.items() if v.get('map_name') == get_current_map_name()})
        widget.set_robot_pose(self._latest_amcl_msg)
        window.layout().addWidget(widget)
        return True

    def open_language_dialog(self):
        dialog = LanguageDialog(self)
        if dialog.exec():
            language = dialog.get_selected_language()
            self.update_language_ui()
            self._conversation.set_language(language)
            self.log(f'Đã đổi ngôn ngữ sang: {language}')

    def update_language_ui(self):
        language = get_language()
        t = startup_text(language)
        self._overview_tab.setText(t['overview'])
        self.btn_waypoints.setText(t['waypoints'])
        self.btn_load_map.setText(t['load_map'])
        self.btn_new_map.setText(t['new_map'])
        self.btn_yumi_connection.setText(t['yumi_connection'])
        self.btn_nav2_start.setText(t['nav2_start'])
        self.btn_nav2_stop.setText(t['nav2_stop'])
        self.btn_reestimate.setText(t['reestimate'])
        self.btn_language.setText(t['language'])
        self._docking_tab.setText(t['docking'])
        self.btn_dev.setText(t['developer'])
        self.stop_button.setText(t['stop'])
        self.resume_button.setText(t['resume'])
        self._render_safety_status()
        self._hint_label.setText(t['hint_rviz'])
        self.exit_button.setText(t['exit'])
        self.header_title_label.setText(t['title'])
        self.btn_map.setText(t['map'])
        self._chat_tab_btn.setText(t['chat_tab'])
        self._rviz_tab_btn.setText(t['rviz_tab'])
        self._rviz_placeholder_label.setText(t['rviz_off_placeholder'])
        self._quick_title_label.setText(t['quick_title'])
        for key, chip in self._quick_legend_labels.items():
            chip.setText(t[key])
        self._quick_save_btn.setText(t['quick_save'])
        self._quick_delete_btn.setText(t['quick_delete'])
        self._quick_run_btn.setText(t['quick_run'])
        for card in (self.stm32_card, self.front_lidar_card, self.rear_lidar_card):
            self._set_card_status(card, card['available'])
        self._render_learning_status()
        if hasattr(self, '_map_window') and self._map_window is not None:
            self._map_window.setWindowTitle(t['map'])
        ctrl = get_selected_controller_info()
        self.btn_dev.setToolTip(f"Controller: {ctrl['name']}")
        self._conversation.set_language(language)

    def open_developer_mode(self):
        dialog = ControllerSelectorDialog(self)
        if not dialog.exec():
            return
        old_id = get_selected_controller_id()
        new_id = dialog.get_selected_controller_id()
        try:
            set_selected_controller_id(new_id)
        except (OSError, ValueError) as exc:
            warning_dialog(self, 'Không thể lưu controller', str(exc))
            return
        ctrl = get_selected_controller_info(new_id)
        self.btn_dev.setToolTip(f"Controller: {ctrl['name']}")
        self.log(f"Đã chọn controller Nav2: {ctrl['name']} ({ctrl['params_path'].name})")
        if self._is_nav2_active():
            if new_id == old_id:
                self.log('Controller này đã được chọn trước đó.')
                return
            lang = get_language()
            title = 'Restart Nav2' if lang == 'en' else 'Khởi động lại Nav2'
            body = (
                f"Controller changed to {ctrl['name']}.\nRestart Nav2 now to apply?"
                if lang == 'en' else
                f"Đã đổi sang {ctrl['name']}.\nBạn có muốn tự tắt và bật lại Nav2 ngay để áp dụng?"
            )
            if confirm_dialog(self, title, body):
                if self._navigation_busy() or self._docking_busy() or self._mission_busy():
                    warning_dialog(
                        self,
                        'Robot đang bận',
                        'Hãy bấm DỪNG và chờ hủy hành trình/docking trước khi khởi động lại Nav2. Lựa chọn controller đã được lưu.',
                    )
                    return
                self._restart_nav2_for_controller()
            else:
                self.log('Đã lưu controller mới; sẽ áp dụng ở lần bật Nav2 tiếp theo.')
        else:
            self.log('Đã lưu controller mới; sẽ dùng khi bật Nav2.')

    def _restart_nav2_for_controller(self):
        self.log('Đang tắt Nav2 để áp dụng controller mới...')
        self.stop_nav2()
        QTimer.singleShot(500, lambda: self._wait_and_start_nav2(15))

    def _wait_and_start_nav2(self, attempts):
        if self._closing or self._closed:
            return
        if not self._is_nav2_active():
            self.log('Nav2 đã tắt xong; đang bật lại với controller mới...')
            self.start_nav2()
            return
        if attempts <= 0:
            self.log('Nav2 vẫn chưa tắt hoàn toàn. Hãy bấm Bật Nav2 và RViz thủ công sau khi tiến trình dừng.')
            return
        QTimer.singleShot(500, lambda: self._wait_and_start_nav2(attempts - 1))

    def _arbiter_callback(self, msg):
        try:
            state = json.loads(msg.data)
            if not isinstance(state, dict) or type(state.get('emergency_stop')) is not bool:
                return
            self._arbiter = state
            self._arbiter_stamp = time.monotonic()
        except (ValueError, TypeError):
            pass

    def _render_safety_status(self, now=None):
        if not hasattr(self, '_safety_card'):
            return
        t = startup_text(get_language())
        stamp = time.monotonic() if now is None else now
        fresh = self._arbiter is not None and stamp - self._arbiter_stamp < 1.0
        locked = bool(self._stop_requested or (fresh and self._arbiter.get('emergency_stop')))
        state = 'locked' if locked else 'ready'
        self._safety_title_label.setText(t['safety_title'])
        self._safety_desc_label.setText(t['safety_desc'])
        self._safety_badge_label.setText(t['safety_locked'] if locked else t['safety_ready'])
        self.stop_button.setText(t['stop'])
        self.resume_button.setText(t['resume'])
        for widget in (self._safety_card, self._safety_badge_label, self.resume_button):
            if widget.property('state') != state:
                widget.setProperty('state', state)
                repolish(widget)

    def stop_robot(self):
        if self.localization_worker is not None:
            self.localization_worker.stop()
        self._stop_requested = True
        self._render_safety_status()
        self._abort_mission('Đã yêu cầu dừng robot.', cancel_nav=False)
        self._cancel_nav2_goals()
        self.navigation_label.setText('Đã yêu cầu hủy hành trình Nav2; PS2 được giữ nguyên.')

    def _cancel_nav2_goals(self):
        self._cancel_docking()
        self.cancel_navigation()
        if self._cancel_all.service_is_ready():
            if self._cancel_all_future is None or self._cancel_all_future.done():
                self._cancel_all_ok = False
                self._cancel_all_future = self._cancel_all.call_async(CancelGoal.Request())
                self._cancel_all_future.add_done_callback(self._cancel_all_done)

    def resume_robot(self):
        if self._navigation_busy() or (self._cancel_all_future is not None and not self._cancel_all_future.done()):
            self.log('Chờ Nav2 xác nhận hủy trước khi cho phép chạy lại.')
            return
        self._stop_requested = False
        self._render_safety_status()
        self.log('Đã cho phép chọn hành trình Nav2 mới. Hành trình cũ không tự chạy tiếp.')

    def _cancel_all_done(self, future):
        if future.cancelled():
            return
        try:
            result = future.result()
            self._cancel_all_ok = result.return_code in (0, 2)
            if not self._cancel_all_ok:
                self.log('Nav2 chưa xác nhận yêu cầu hủy; nhấn Dừng để thử lại.')
        except Exception as exc:
            self.log(f'Lỗi yêu cầu hủy các mục tiêu Nav2: {exc}')

    def stop_nav2(self):
        self._abort_mission('Đã yêu cầu tắt Nav2.', cancel_nav=False)
        if self._nav_process is None and self._rviz_process is None:
            if self._navigation_busy() or (self._arbiter and self._arbiter.get('navigation_busy')):
                self._cancel_nav2_goals()
                self.log('Đang hủy mục tiêu. Nhấn tắt Nav2 lại sau khi đã hủy.')
                return
            try:
                pid = stop_previous_yumi_nav2(SOURCE_PATH)
                if pid is None:
                    self.log('Không tìm thấy phiên Nav2 cũ do Yumi khởi chạy trên máy này.')
                else:
                    self.log(f'Đã gửi yêu cầu tắt phiên Nav2/RViz cũ (PID {pid}). '
                             'Chờ phiên dừng rồi bấm Bật Nav2 và RViz.')
            except ProcessLookupError:
                self.log('Phiên Nav2 cũ đã thoát.')
            except (OSError, RuntimeError) as exc:
                self.log(f'Không thể tắt phiên Nav2 cũ: {exc}')
            return
        self._cancel_nav2_goals()
        if self._navigation_busy():
            self.log('Đang hủy mục tiêu. Nhấn tắt Nav2 lại sau khi đã hủy.')
            return
        try:
            for attr in ('_nav_process', '_rviz_process'):
                proc = getattr(self, attr)
                if proc is not None:
                    proc.stop()
                    setattr(self, attr, None)
            if self._cancel_all_future is not None and not self._cancel_all_future.done():
                self._cancel_all_future.cancel()
            self._cancel_all_future = None
            self._cancel_all_ok = False
            self._allow_pose_save = False
            self._latest_pose = None
            self._latest_amcl_msg = None
            self._update_rviz_visibility()
            self.navigation_label.setText('Điều hướng: Nav2 đã tắt')
            self.log('Đã tắt Nav2/RViz và phần cứng do giao diện khởi chạy.')
        except Exception as exc:
            self.log(f'Không thể tắt Nav2/RViz: {exc}')

    def _nav2_hardware_arguments(self):
        nodes = set(self._ros_node.get_node_names_and_namespaces())
        def enabled(flag, running):
            return f" {flag}:={'false' if running else 'true'}"
        # These components are launched as groups; do not duplicate half a group.
        groups = {
            'start_ekf': [('odom_frame_publisher', '/'), ('ekf_filter_node', '/')],
            'start_lidar_processing': [('scan_front_filter', '/'),
                                       ('scan_rear_filter', '/'), ('dual_laser_merger', '/')],
        }
        arguments = ' start_robot:=true'
        for flag, members in groups.items():
            present = [member in nodes for member in members]
            if any(present) and not all(present):
                raise RuntimeError('Nhóm phần cứng đang chạy thiếu node: ' + flag
                                   + '. Hãy dừng phiên hardware cũ rồi bấm bật Nav2 lại.')
            arguments += enabled(flag, all(present))
        arguments += enabled('start_state', ('robot_state_publisher', '/') in nodes)
        arguments += enabled('publish_joint_states', any(
            name in ('joint_state_publisher', 'joint_state_publisher_gui') for name, ns in nodes))
        arguments += enabled('start_front_lidar', self._ros_node.count_publishers(SETTINGS['front_scan_topic']) > 0)
        arguments += enabled('start_rear_lidar', self._ros_node.count_publishers(SETTINGS['rear_scan_topic']) > 0)
        # A system Agent can already own UDP 8888 while waiting for the MCU.
        agent_running = (self._ros_node.count_publishers(SETTINGS['odom_topic']) > 0
                         or ('micro_ros_agent', '/') in nodes)
        if not agent_running:
            try:
                sockets = subprocess.run(
                    ['ss', '-Hlun', 'sport = :8888'],
                    capture_output=True, check=True, timeout=0.5,
                )
                agent_running = bool(sockets.stdout.strip())
            except (OSError, subprocess.SubprocessError) as exc:
                self.log(f'Chưa kiểm tra được cổng Agent 8888: {exc}')
        if not agent_running and not self._has_ros_package('micro_ros_agent'):
            self.log('Chưa cài gói micro_ros_agent; tạm bỏ qua kết nối STM32 (start_agent:=false).')
            agent_running = True
        arguments += enabled('start_agent', agent_running)
        arguments += enabled('start_velocity_arbiter', ('velocity_arbiter', '/') in nodes)
        return arguments

    def _has_ros_package(self, package_name):
        if (Path(SOURCE_PATH) / 'install' / package_name).is_dir():
            return True
        try:
            get_package_prefix(package_name)
            return True
        except PackageNotFoundError:
            return False

    def start_nav2(self):
        if self._nav_process is not None and self._nav_process.poll() is None:
            self.log('Nav2 do giao diện khởi chạy vẫn đang hoạt động.')
            self._show_main_view('rviz')
            return
        if not get_current_map_path():
            self.log('Hãy tải bản đồ trước khi bật Nav2.')
            return
        if self._nav_client.server_is_ready() or self._map_parameters.services_are_ready():
            self.log('Nav2 hoặc map_server đã chạy bên ngoài giao diện; giữ phiên hiện tại.')
            self._show_main_view('rviz')
            return
        mapping = getattr(self, '_new_map_dialog', None)
        if mapping is not None and mapping.mapping_process is not None:
            self.log('Hãy kết thúc tạo bản đồ trước khi bật Nav2.')
            return
        setup_error = workspace_setup_error()
        if setup_error:
            self.navigation_label.setText('Điều hướng: ' + setup_error)
            self.log('Không thể bật Nav2: ' + setup_error)
            return
        try:
            ctrl = get_selected_controller_info()
            params_path = ctrl['params_path']
            if not params_path.is_file():
                self.log(f'Không tìm thấy file cấu hình controller: {params_path}')
                return
            arguments = self._nav2_hardware_arguments()
            self._nav_process = MappingProcess(shell_source_workspace(
                robot_command('nav2_command', map=get_current_map_path(), params_file=str(params_path)) + arguments))
            if not SETTINGS['nav2_opens_rviz']:
                self._rviz_process = MappingProcess(shell_source_workspace(SETTINGS['rviz_command']))
            self._allow_pose_save = False
            QTimer.singleShot(1000, self.restore_last_robot_pose)
            self._show_main_view('rviz')
            self.log(f"Đã yêu cầu bật phần cứng còn thiếu, Nav2 ({ctrl['name']}) và RViz. Đang chờ khôi phục vị trí cũ hoặc đặt lại trong RViz.")
        except Exception as exc:
            self.log(f'Không thể khởi chạy Nav2/RViz: {exc}')

    def closeEvent(self, event):
        if self._closed:
            event.accept()
            return
        if self._closing:
            event.ignore()
            return
        self._closing = True
        self.stop_robot()
        deadline = time.monotonic()+3.0
        while self._navigation_busy() and time.monotonic()<deadline:
            rclpy.spin_once(self._ros_node, timeout_sec=0.05)
        if self._navigation_busy():
            self.log('Chưa xác nhận Nav2 đã hủy. Chờ rồi đóng lại giao diện.')
            self._closing = False
            event.ignore()
            return
        dialog = getattr(self, '_new_map_dialog', None)
        if dialog is not None and not dialog.close():
            self._closing = False
            event.ignore()
            return
        if self._docking is not None:
            self._docking.stop_process()        # D435i cần vài giây, cho tắt song song với Nav2
            self.log_box.repaint()
        try:
            for proc in (self._nav_process,self._rviz_process):
                if proc is not None:
                    proc.stop()
        except Exception as exc:
            self.log(f'Chưa dừng được tiến trình: {exc}')
            self._closing = False
            event.ignore()
            return
        if self.localization_worker is not None:
            self.localization_worker.stop()
        loc_thread = getattr(self, 'localization_thread', None)
        if loc_thread is not None:
            loc_thread.join(timeout=1.0)
        if self._docking is not None:
            self._docking.shutdown()
        if getattr(self, '_map_window', None) is not None:
            self._map_window.close()
        if self._yumi_connection_dialog is not None:
            self._yumi_connection_dialog.disconnect()
            self._yumi_connection_dialog.close()
        if hasattr(self, '_rviz_view') and self._rviz_view is not None:
            self._rviz_view.shutdown()
        self._conversation.shutdown()
        self.hindsight.stop()
        for timer in (self._ros_spin_timer, self.status_timer, self.clock_timer, self._reestimate_pulse_timer):
            timer.stop()
        self._closed = True
        self._ros_node.destroy_node()
        event.accept()

    def _stm32_odom_callback(self, msg):
        self._stm32_last_msg_time = time.monotonic()

    def _lidar_callback(self, which):
        if which == 'front':
            self._front_lidar_last_msg_time = time.monotonic()
        else:
            self._rear_lidar_last_msg_time = time.monotonic()

    def _make_status_card(self, device_name):
        card = QWidget()
        card.setObjectName("status-card")
        card.setProperty("state", "checking")
        card.setMinimumHeight(104)
        layout = QHBoxLayout(card)
        layout.setContentsMargins(8, 12, 8, 12)
        layout.setSpacing(6)
        dot = QLabel()
        dot.setObjectName("device-icon")
        dot.setFixedSize(28, 28)
        dot.setAlignment(Qt.AlignmentFlag.AlignCenter)
        dot.setPixmap(startup_icon(device_name, size=24).pixmap(QSize(24, 24)))
        info = QVBoxLayout()
        name = QLabel(device_name)
        name.setObjectName("device-name")
        name.setWordWrap(True)
        state = QLabel()
        state.setObjectName("device-state")
        state.setWordWrap(True)
        info.addWidget(name)
        info.addWidget(state)
        layout.addWidget(dot)
        layout.addLayout(info, 1)
        detail = None
        if device_name == "STM32":
            detail = QPushButton("i")
            detail.setObjectName("diagnostics-btn")
            detail.setFixedSize(48, 48)
            detail.clicked.connect(self.show_stm32_diagnostics)
            layout.addWidget(detail)
        result = dict(widget=card, dot=dot, state=state, name=name,
                      device=device_name, available=None, detail_btn=detail)
        self._set_card_status(result, None)
        return result

    def _set_card_status(self, card, available):
        card["available"] = available
        state = "checking" if available is None else "online" if available else "offline"
        t = startup_text(get_language())
        card["state"].setText(t[state])
        card["name"].setText(t.get(card["device"], card["device"]))
        card["widget"].setAccessibleName(card["name"].text() + ": " + t[state])
        if card["widget"].property("state") != state:
            card["widget"].setProperty("state", state)
            repolish(card["widget"])
        if card["detail_btn"] is not None:
            card["detail_btn"].setToolTip(t["diagnostics"])
            card["detail_btn"].setAccessibleName(t["diagnostics"])

    def update_status(self):
        if self._closing or self._closed or not rclpy.ok():
            return
        now = time.monotonic()
        self._sync_active_map(now)
        self._update_rviz_visibility()
        if self._docking is not None:
            self._docking.check()
            self._rviz_view.set_goal_enabled(not self._docking_busy())
        ready = self._nav_client.server_is_ready()
        fresh = self._arbiter is not None and now - self._arbiter_stamp < 1.0
        self._render_safety_status(now)
        nav_starting = self._nav_process is not None and self._nav_process.poll() is None
        if self._stop_requested and (ready or nav_starting):
            confirmed = (not self._navigation_busy() and self._cancel_all_future is not None
                         and self._cancel_all_future.done() and self._cancel_all_ok
                         and fresh and not self._arbiter.get('navigation_busy', True))
            message = 'Đã hủy hành trình Nav2' if confirmed else 'Đang yêu cầu dừng; chưa đủ xác nhận'
        elif fresh and self._arbiter.get('emergency_stop'):
            message = 'Đang khóa dừng tại bộ phân xử vận tốc'
        elif self._docking_busy():
            message = 'đang docking'
        elif ready:
            message = 'Nav2 sẵn sàng'
        elif nav_starting:
            scans = (self._front_lidar_last_msg_time, self._rear_lidar_last_msg_time)
            if all(stamp is not None and now - stamp < 3.0 for stamp in scans):
                message = 'Chờ định vị: dùng 2D Pose Estimate trong RViz'
            else:
                message = 'Đang khởi chạy Nav2, chờ dữ liệu từ hai LiDAR'
        else:
            message = 'Nav2 chưa sẵn sàng'
        self.navigation_label.setText('Điều hướng: ' + message)
        for attr in ('_nav_process', '_rviz_process'):
            proc = getattr(self, attr)
            if proc is not None and proc.poll() is not None:
                self.log('Tiến trình đã kết thúc: ' + proc.error_detail())
                proc.stop()
                setattr(self, attr, None)

        stm32_available = (
            self._stm32_last_msg_time is not None and
            now - self._stm32_last_msg_time < 3.0
        )
        self._set_card_status(self.stm32_card, stm32_available)
        if self.prev_stm32_status is not None and self.prev_stm32_status != stm32_available:
            self.log("Mất kết nối STM32" if not stm32_available else "Đã khôi phục kết nối STM32")
        self.prev_stm32_status = stm32_available

        front_available = (
            self._front_lidar_last_msg_time is not None and
            now - self._front_lidar_last_msg_time < 3.0
        )
        self._set_card_status(self.front_lidar_card, front_available)
        if self.prev_lidar_status is not None and self.prev_lidar_status != front_available:
            self.log("Mất kết nối LiDAR trước" if not front_available else "Đã khôi phục kết nối LiDAR trước")
        self.prev_lidar_status = front_available

        rear_available = (
            self._rear_lidar_last_msg_time is not None and
            now - self._rear_lidar_last_msg_time < 3.0
        )
        self._set_card_status(self.rear_lidar_card, rear_available)
        if self.prev_lidar_rear_status is not None and self.prev_lidar_rear_status != rear_available:
            self.log("Mất kết nối LiDAR sau" if not rear_available else "Đã khôi phục kết nối LiDAR sau")
        self.prev_lidar_rear_status = rear_available

    def _load_waypoints(self):
        try:
            data, _ = load_waypoint_file(self._waypoints_file)

            self.log(
                f"Đã tải {len(data)} địa điểm"
            )

            return data

        except Exception as e:
            self.log(
                f"Lỗi đọc waypoints.json: {e}"
            )
            return {}

    def _ensure_yumi_dialog(self):
        if self._yumi_connection_dialog is None:
            dialog = YumiConnectionDialog(self)
            dialog.job_started.connect(self._on_yumi_job_started)
            dialog.job_done.connect(self._on_yumi_job_done)
            dialog.job_error.connect(self._on_yumi_job_error)
            dialog.connection_lost.connect(self._on_yumi_connection_lost)
            self._yumi_connection_dialog = dialog
        return self._yumi_connection_dialog

    def open_yumi_connection(self):
        dialog = self._ensure_yumi_dialog()
        dialog.show()
        dialog.raise_()
        dialog.activateWindow()

    def start_new_map(self):
        if self._map_loading or (self._nav_process is not None and self._nav_process.poll() is None) or self._nav_client.server_is_ready():
            self.log('Hãy tắt Nav2 trước khi tạo bản đồ.')
            return
        if getattr(self, '_new_map_dialog', None) is None:
            self._new_map_dialog = NewMapUI(self)
        self._new_map_dialog.show()
        self._new_map_dialog.raise_()
        self._new_map_dialog.activateWindow()

    def _sync_active_map(self, now):
        if self._map_loading or now - self._map_query_time < 2.0:
            return
        if self._map_query is not None and not self._map_query.done():
            return
        if not self._map_parameters.services_are_ready():
            return
        self._map_query_time = now
        self._map_query = self._map_parameters.get_parameters(['yaml_filename'])
        self._map_query.add_done_callback(self._active_map_received)

    def _active_map_received(self, future):
        if self._map_loading:
            return
        try:
            values = future.result().values
            path = values[0].string_value if values else ''
            if path and path != self._map_parameter_path:
                self._map_parameter_path = path
                map_utils.ACTIVE_MAP_PATH = path
                self._allow_pose_save = False
                self._latest_pose = None
                self._latest_amcl_msg = None
                self._last_nav_origin = None
                self._refresh_quick_slots(reload_disk=True)
                self._refresh_map_window()
                self.log('Bản đồ Nav2 đang dùng: ' + path)
        except Exception as exc:
            self.log('Chưa đọc được bản đồ Nav2: ' + str(exc))

    def load_map(self):
        if self._map_loading:
            return
        mapping = getattr(self, '_new_map_dialog', None)
        if mapping is not None and mapping.mapping_process is not None:
            self.log('Hãy kết thúc tạo bản đồ trước khi đổi bản đồ.')
            return
        if self._navigation_busy() or (self._arbiter and self._arbiter.get('navigation_busy')):
            self.log('Hãy bấm DỪNG và chờ hủy mục tiêu trước khi đổi bản đồ.')
            return
        dialog = LoadMapDialog(self)
        if not dialog.exec():
            return
        name = dialog.get_selected_map()
        if not name:
            return
        if self._map_loader.service_is_ready():
            request = LoadMap.Request()
            request.map_url = str(map_utils.MAPS_DIRECTORY / (name + '.yaml'))
            self._map_loading = True
            future = self._map_loader.call_async(request)
            future.add_done_callback(lambda done: self._map_loaded(done, name))
            self.log('Đang yêu cầu Nav2 thay bản đồ: ' + name)
        elif self._nav_client.server_is_ready() or (self._nav_process and self._nav_process.poll() is None):
            self.log('Nav2 đang chạy nhưng dịch vụ tải bản đồ chưa sẵn sàng. Chưa thay bản đồ.')
        elif update_map_files(name, self.log):
            map_utils.ACTIVE_MAP_PATH = None
            self._allow_pose_save = False
            self._latest_pose = None
            self._latest_amcl_msg = None
            self._last_nav_origin = None
            self._refresh_quick_slots(reload_disk=True)
            self._refresh_map_window()

    def _map_loaded(self, future, name):
        self._map_loading = False
        try:
            response = future.result()
            if response.result != LoadMap.Response.RESULT_SUCCESS:
                self.log('Nav2 từ chối tải bản đồ, mã lỗi: ' + str(response.result))
                return
            map_utils.ACTIVE_MAP_PATH = str(map_utils.MAPS_DIRECTORY / (name + '.yaml'))
            update_map_files(name, self.log)
            self._allow_pose_save = False
            self._latest_pose = None
            self._latest_amcl_msg = None
            self._last_nav_origin = None
            self._refresh_quick_slots(reload_disk=True)
            self._refresh_map_window()
            self.log('Đã thay bản đồ Nav2. Hãy đặt lại vị trí ban đầu trong RViz.')
        except Exception as exc:
            self.log('Không xác nhận được tải bản đồ: ' + str(exc))

    def open_destination_dialog(self):
        if getattr(self, '_destination_dialog', None) is None:
            self._destination_dialog = DestinationDialog(self)
        self._destination_dialog.show()
        self._destination_dialog.raise_()
        self._destination_dialog.activateWindow()

    def open_waypoint_picker(self):
        self._waypoints = self._load_waypoints()
        dialog = WaypointPickerDialog(self._waypoints, get_current_map_name(), self, self.delete_waypoint)
        if dialog.exec() and dialog.get_selected_key():
            self._run_waypoint_sequence([dialog.get_selected_key()])

    def open_path_manager(self):
        path = os.path.join(str(UI_DIRECTORY), 'multi_waypoints.json')
        while True:
            current_map = get_current_map_name()
            dialog = PathManagerDialog(path, current_map, self)
            dialog.run_path_requested.connect(self._run_waypoint_sequence)
            if dialog.exec() != 2:
                break
            self._waypoints = self._load_waypoints()
            NewPathDialog(self._waypoints, current_map, path, self).exec()

    def _conversation_context(self):
        map_name = get_current_map_name()
        waypoints_info = []
        routes_info = []
        try:
            waypoints, _ = load_waypoint_file(self._waypoints_file)
            for key, item in waypoints.items():
                if item.get('map_name') == map_name:
                    waypoints_info.append({
                        'name': item.get('display_name', key),
                        'aliases': list(item.get('aliases', [])),
                    })
        except (OSError, ValueError, KeyError, TypeError):
            pass
        try:
            routes_path = UI_DIRECTORY / 'multi_waypoints.json'
            routes = json.loads(routes_path.read_text(encoding='utf-8'))
            if isinstance(routes, dict):
                routes_info = [
                    label for label, route in routes.items()
                    if isinstance(route, dict) and route.get('map_name') == map_name
                ]
        except (OSError, ValueError, KeyError, TypeError):
            pass
        return {
            'map_name': map_name,
            'waypoints': waypoints_info,
            'routes': routes_info,
            'yumi_actions': dict(YUMI_ACTIONS),
            'has_current_pose': self._latest_pose is not None,
            'has_previous_origin': bool(
                self._last_nav_origin and self._last_nav_origin.get('map_name') == map_name
            ),
        }

    @staticmethod
    def _encode_return_here(pose):
        return (
            f'__return_here__:{pose.position.x:.6f};{pose.position.y:.6f};'
            f'{pose.orientation.z:.6f};{pose.orientation.w:.6f}'
        )

    def _record_nav_origin(self):
        map_name = get_current_map_name()
        if self._latest_pose is not None and map_name:
            self._last_nav_origin = {
                'map_name': map_name,
                'token': self._encode_return_here(self._latest_pose),
            }

    def _resolve_relative_nav(self, kind, map_name, has_prior_nav):
        if kind == 'return_here' and has_prior_nav:
            if self._latest_pose is None:
                return None, 'Robot chưa có vị trí AMCL hiện tại nên chưa ghi nhớ được vị trí để quay lại.'
            return ('vị trí hiện tại', [self._encode_return_here(self._latest_pose)]), None
        if not self._last_nav_origin or self._last_nav_origin.get('map_name') != map_name:
            return None, 'Chưa có vị trí xuất phát của chuyến đi trước trên bản đồ hiện tại để quay lại.'
        return ('vị trí trước đó', [self._last_nav_origin['token']]), None

    def _resolve_conversation_destination(self, kind, name, map_name):
        waypoints, _ = load_waypoint_file(self._waypoints_file)
        norm = normalize_name(str(name or '')).strip(' ,.!?')
        if not norm:
            return None
        if kind == 'waypoint':
            digits = {'khong': '0', 'mot': '1', 'hai': '2', 'ba': '3', 'bon': '4',
                      'nam': '5', 'sau': '6', 'bay': '7', 'tam': '8', 'chin': '9', 'muoi': '10'}
            stripped = re.sub(r'^(?:(?:phong|dia diem|diem|so|vi tri|nut|waypoint)\s+)+', '', norm)
            candidates = {norm, stripped}
            if stripped in QUICK_SLOT_WORD_TO_NUM:
                candidates.add(QUICK_SLOT_WORD_TO_NUM[stripped])
            room = re.fullmatch(r'(?:(?:phong|dia diem|diem|so|vi tri|nut|waypoint)\s+)*(?:x|ich)\s*(.+)', norm)
            if room:
                parts = re.split(r'\s*(?:\.|cham)\s*', room[1])
                parts = [digits.get(part, part) for part in parts]
                if all(part.isdecimal() for part in parts):
                    candidates.add('x' + '.'.join(parts))
            matches = [
                (item['display_name'], [key])
                for key, item in waypoints.items()
                if item['map_name'] == map_name
                and candidates.intersection(
                    normalize_name(identity) for identity in
                    (key, item['display_name'], *item['aliases'])
                )
            ]
        else:
            path = UI_DIRECTORY / 'multi_waypoints.json'
            routes = json.loads(path.read_text(encoding='utf-8'))
            if not isinstance(routes, dict):
                raise ValueError('Invalid route file')
            matches = [
                (label, route.get('sequence'))
                for label, route in routes.items()
                if isinstance(route, dict) and route.get('map_name') == map_name
                and normalize_name(label) == norm
            ]
        if len(matches) != 1:
            return None
        label, sequence = matches[0]
        if not isinstance(sequence, list) or not sequence:
            return None
        keys = [resolve_waypoint(waypoints, key, map_name) for key in sequence]
        if any(key is None for key in keys):
            return None
        return label, keys, [waypoints[key] for key in keys]

    def _mission_busy(self):
        return bool(self._active_mission_step or self._mission_steps)

    def _nav_precheck_error(self):
        mapping = getattr(self, '_new_map_dialog', None)
        if mapping is not None and mapping.mapping_process is not None:
            return 'Hãy kết thúc tạo bản đồ trước khi điều hướng.'
        if self._map_loading:
            return 'Đang thay bản đồ; hãy chờ hoàn tất và đặt lại vị trí trong RViz.'
        if (self._stop_requested or not self._arbiter
                or time.monotonic() - self._arbiter_stamp > 1.0
                or self._arbiter.get('emergency_stop')
                or not self._arbiter.get('healthy')):
            return 'Bộ phân xử vận tốc chưa sẵn sàng hoặc đang khóa dừng.'
        return None

    def _yumi_precheck_error(self):
        dialog = self._yumi_connection_dialog
        if dialog is None or not dialog.is_connected():
            return 'Chưa kết nối TCP tới YuMi. Đã hủy toàn bộ lệnh.'
        if dialog.is_busy():
            return 'YuMi đang bận thực hiện hành động khác. Đã hủy toàn bộ lệnh.'
        return None

    def _validate_mission_plan(self, raw_steps, map_name):
        if not isinstance(raw_steps, list) or not raw_steps:
            return None, 'Chuỗi lệnh điều khiển trống.'
        if len(raw_steps) > 20:
            return None, 'Chuỗi lệnh quá dài (tối đa 20 bước).'
        if self._mission_busy() or self._navigation_busy():
            return None, 'Robot đang thực hiện nhiệm vụ khác. Hãy dừng hoặc chờ hoàn tất trước.'

        uses_nav = any(isinstance(s, dict) and s.get('mode') in ('nav', 'parallel') for s in raw_steps)
        uses_yumi = any(isinstance(s, dict) and s.get('mode') in ('yumi', 'parallel') for s in raw_steps)

        if uses_yumi:
            yumi_err = self._yumi_precheck_error()
            if yumi_err:
                return None, yumi_err
        if uses_nav:
            nav_err = self._nav_precheck_error()
            if nav_err:
                return None, nav_err

        validated = []
        seen_nav_step = False
        for raw in raw_steps:
            if not isinstance(raw, dict):
                return None, 'Bước lệnh không hợp lệ.'
            mode = raw.get('mode')
            if mode == 'nav':
                kind = raw.get('kind')
                target = raw.get('target', '')
                if kind in ('return_here', 'previous_pose'):
                    resolved, err = self._resolve_relative_nav(kind, map_name, seen_nav_step)
                    if err:
                        return None, err
                    label, sequence = resolved
                    summary = f'Quay lại {label}'
                elif kind in ('waypoint', 'route'):
                    destination = self._resolve_conversation_destination(kind, target, map_name)
                    if destination is None:
                        target_type = 'lộ trình' if kind == 'route' else 'địa điểm'
                        return None, f'Không tìm thấy {target_type} "{target}" phù hợp duy nhất trên bản đồ hiện tại.'
                    label, sequence, _ = destination
                    prefix = 'Chạy lộ trình' if kind == 'route' else 'Đi tới'
                    summary = f'{prefix}: {label}'
                else:
                    return None, 'Loại đích điều hướng không hợp lệ.'
                seen_nav_step = True
                validated.append({
                    'mode': 'nav',
                    'nav_kind': kind,
                    'nav_target': target,
                    'nav_label': label,
                    'nav_sequence': sequence,
                    'yumi_action': None,
                    'yumi_label': None,
                    'summary': summary,
                })
            elif mode == 'yumi':
                action = str(raw.get('action') or '').strip().upper()
                if action not in YUMI_ACTIONS:
                    return None, f'Hành động YuMi không hỗ trợ: {action}.'
                yumi_label = YUMI_ACTIONS[action]
                validated.append({
                    'mode': 'yumi',
                    'nav_kind': None,
                    'nav_target': None,
                    'nav_label': None,
                    'nav_sequence': None,
                    'yumi_action': action,
                    'yumi_label': yumi_label,
                    'summary': f'YuMi thực hiện: {yumi_label}',
                })
            elif mode == 'parallel':
                nav_info = raw.get('nav')
                action = str(raw.get('yumi') or '').strip().upper()
                if not isinstance(nav_info, dict) or nav_info.get('kind') not in ('waypoint', 'route', 'return_here', 'previous_pose'):
                    return None, 'Lệnh song song thiếu thông tin đích di chuyển.'
                if action not in YUMI_ACTIONS:
                    return None, f'Hành động YuMi không hỗ trợ: {action}.'
                kind = nav_info['kind']
                target = nav_info.get('target', '')
                yumi_label = YUMI_ACTIONS[action]
                if kind in ('return_here', 'previous_pose'):
                    resolved, err = self._resolve_relative_nav(kind, map_name, seen_nav_step)
                    if err:
                        return None, err
                    label, sequence = resolved
                    summary = f'Vừa quay lại {label} vừa YuMi thực hiện: {yumi_label}'
                else:
                    destination = self._resolve_conversation_destination(kind, target, map_name)
                    if destination is None:
                        target_type = 'lộ trình' if kind == 'route' else 'địa điểm'
                        return None, f'Không tìm thấy {target_type} "{target}" phù hợp duy nhất trên bản đồ hiện tại.'
                    label, sequence, _ = destination
                    prefix = 'chạy lộ trình' if kind == 'route' else 'đi tới'
                    summary = f'Vừa {prefix} {label} vừa YuMi thực hiện: {yumi_label}'
                seen_nav_step = True
                validated.append({
                    'mode': 'parallel',
                    'nav_kind': kind,
                    'nav_target': target,
                    'nav_label': label,
                    'nav_sequence': sequence,
                    'yumi_action': action,
                    'yumi_label': yumi_label,
                    'summary': summary,
                })
            elif mode == 'system':
                command = str(raw.get('command') or '').strip()
                if not command:
                    return None, 'Lệnh điều khiển hệ thống chưa rõ ràng.'
                safe, reason = check_system_command_safety(command, language=get_language())
                if not safe:
                    return None, reason
                validated.append({
                    'mode': 'system',
                    'nav_kind': None,
                    'nav_target': None,
                    'nav_label': None,
                    'nav_sequence': None,
                    'yumi_action': None,
                    'yumi_label': None,
                    'system_command': command,
                    'summary': f'Điều khiển hệ thống: {command}',
                })
            else:
                return None, f'Kiểu bước lệnh không hỗ trợ: {mode}.'
        return validated, None

    def _start_mission_plan(self, validated_steps):
        if any(step.get('mode') in ('nav', 'parallel') for step in validated_steps):
            self._record_nav_origin()
        self._mission_generation += 1
        self._mission_steps = [
            {
                **step,
                'nav_done': step['mode'] in ('yumi', 'system'),
                'yumi_done': step['mode'] in ('nav', 'system'),
                'system_done': step['mode'] != 'system',
                'yumi_dispatched': False,
                'nav_generation': None,
            }
            for step in validated_steps
        ]
        self._active_mission_step = None
        return self._start_next_mission_step(self._mission_generation)

    def _start_next_mission_step(self, mission_gen):
        if mission_gen != self._mission_generation or self._closing or self._closed or self._stop_requested:
            return False
        if not self._mission_steps:
            self._active_mission_step = None
            self.log('[mission] Đã hoàn thành toàn bộ chuỗi lệnh điều khiển.')
            return True

        step = self._mission_steps.pop(0)
        self._active_mission_step = step
        self.log(f"[mission] Bắt đầu bước: {step['summary']}")

        if step['mode'] == 'system':
            command = step['system_command']
            language = get_language()

            def _run_step():
                ok, msg, method = execute_system_command(command, language=language, timeout=60)
                if not self._closed:
                    self._system_step_finished.emit(mission_gen, ok, f'{msg}' if msg else f'[{method}]')

            threading.Thread(target=_run_step, name='yumi-system-step', daemon=True).start()
            return True

        if step['mode'] == 'yumi':
            yumi_err = self._yumi_precheck_error()
            if yumi_err:
                self._abort_mission(yumi_err, cancel_nav=False)
                return False
            step['yumi_dispatched'] = True
            ok, err = self._yumi_connection_dialog.send_job(step['yumi_action'], step['yumi_label'])
            if not ok:
                self._abort_mission(err, cancel_nav=False)
                return False
            return True

        if step['mode'] == 'parallel':
            yumi_err = self._yumi_precheck_error()
            if yumi_err:
                self._abort_mission(yumi_err, cancel_nav=False)
                return False

        started = self._run_waypoint_sequence(step['nav_sequence'], from_mission=True)
        if not started:
            self._abort_mission('Không gửi được mục tiêu điều hướng tới Nav2.', cancel_nav=False)
            return False
        return True

    def _on_mission_nav_accepted(self, generation):
        step = self._active_mission_step
        if step is None or step['nav_generation'] != generation:
            return
        if step['mode'] != 'parallel' or step['yumi_dispatched']:
            return
        yumi_err = self._yumi_precheck_error()
        if yumi_err:
            self._abort_mission(yumi_err, cancel_nav=True)
            return
        step['yumi_dispatched'] = True
        ok, err = self._yumi_connection_dialog.send_job(step['yumi_action'], step['yumi_label'])
        if not ok:
            self._abort_mission(err, cancel_nav=True)
            return
        self.log(f"[mission] Nav2 đã nhận mục tiêu; đã gửi lệnh YuMi song song: {step['yumi_label']} ({step['yumi_action']}).")

    def _on_mission_nav_finished(self, generation, succeeded, reason=''):
        step = self._active_mission_step
        if step is None or step['nav_generation'] != generation:
            return
        if not succeeded:
            self._abort_mission(reason or 'Điều hướng Nav2 thất bại hoặc bị hủy.', cancel_nav=False)
            return
        step['nav_done'] = True
        self._check_active_mission_step_complete()

    def _on_yumi_job_started(self, job):
        self.log(f'[YuMi] Bắt đầu thực hiện: {job}')

    def _on_yumi_job_done(self, job):
        self.log(f'[YuMi] Đã hoàn thành: {job}')
        step = self._active_mission_step
        if step is None or step['mode'] not in ('yumi', 'parallel'):
            return
        if not step['yumi_dispatched'] or step['yumi_done']:
            return
        step['yumi_done'] = True
        self._check_active_mission_step_complete()

    def _on_yumi_job_error(self, message):
        self.log(f'[YuMi] Báo lỗi: {message}')
        if self._mission_busy():
            self._abort_mission(f'YuMi báo lỗi ({message}).', cancel_nav=True)

    def _on_yumi_connection_lost(self, detail):
        self.log(f'[YuMi] {detail}')
        if self._mission_busy():
            self._abort_mission(f'Mất kết nối TCP tới YuMi ({detail}).', cancel_nav=True)

    def _on_system_step_finished(self, mission_gen, ok, msg):
        if mission_gen != self._mission_generation or self._closing or self._closed:
            return
        step = self._active_mission_step
        if step is None or step['mode'] != 'system':
            return
        self.log(f'[system] {msg}')
        if hasattr(self, '_conversation') and self._conversation is not None:
            self._conversation.notify_async_reply(msg)
        if not ok:
            self._abort_mission(msg, cancel_nav=False)
            return
        step['system_done'] = True
        self._check_active_mission_step_complete()

    def _on_standalone_system_finished(self, ok, msg):
        if self._closing or self._closed:
            return
        prefix = 'ok' if ok else 'err'
        self.log(f'[system:{prefix}] {msg}')
        if hasattr(self, '_conversation') and self._conversation is not None:
            self._conversation.notify_async_reply(msg)

    def _check_active_mission_step_complete(self):
        step = self._active_mission_step
        if step is None:
            return
        if step['nav_done'] and step['yumi_done'] and step.get('system_done', True):
            self.log(f"[mission] Hoàn tất bước: {step['summary']}")
            self._active_mission_step = None
            mission_gen = self._mission_generation
            QTimer.singleShot(300, lambda mg=mission_gen: self._start_next_mission_step(mg))

    def _abort_mission(self, reason, cancel_nav=False):
        had_mission = self._mission_busy()
        self._mission_generation += 1
        self._mission_steps.clear()
        self._active_mission_step = None
        if had_mission:
            self.log(f'[mission] Đã hủy các bước còn lại: {reason}')
        if cancel_nav and self._navigation_busy():
            self.cancel_navigation()

    def _handle_conversation_command(self, kind, name):
        if kind == 'stop':
            self.stop_robot()
            return 'Đã yêu cầu hủy điều hướng Nav2 và chuỗi lệnh hiện tại.'
        if kind == 'plan':
            try:
                map_name = get_current_map_name()
                validated, error = self._validate_mission_plan(name, map_name)
                if error:
                    return error
                has_robot_motion = any(s['mode'] in ('nav', 'yumi', 'parallel') for s in validated)
                if not has_robot_motion:
                    language = get_language()
                    if len(validated) == 1 and is_fast_path_command(validated[0]['system_command']):
                        ok, msg, method = execute_system_command(
                            validated[0]['system_command'], language=language, timeout=60
                        )
                        self.log(f'[system:{method}] {msg}')
                        return msg

                    commands = [s['system_command'] for s in validated]

                    def _run_standalone():
                        messages = []
                        all_ok = True
                        for cmd in commands:
                            ok, msg, method = execute_system_command(cmd, language=language, timeout=60)
                            messages.append(msg)
                            if not ok:
                                all_ok = False
                                break
                        final_msg = ' '.join(m for m in messages if m).strip()
                        if not self._closed:
                            self._standalone_system_finished.emit(all_ok, final_msg)

                    threading.Thread(target=_run_standalone, name='yumi-system-cmd', daemon=True).start()
                    first_cmd = commands[0]
                    if language == 'en':
                        return f'Working on: {first_cmd}. I will let you know when it is done.'
                    return f'Mình đang nhờ hệ thống thực hiện: {first_cmd}. Xong mình sẽ báo lại ngay.'
                summary_lines = [f'{idx}. {step["summary"]}' for idx, step in enumerate(validated, 1)]
                prompt = 'Thực hiện chuỗi lệnh sau?\n\n' + '\n'.join(summary_lines)
                if not confirm_dialog(self, 'Xác nhận lệnh điều khiển', prompt):
                    return 'Đã hủy yêu cầu điều khiển.'
                if self._closing or self._closed or get_current_map_name() != map_name:
                    return 'Bản đồ hoặc trạng thái giao diện đã thay đổi. Hãy gửi lại lệnh.'
                revalidated, error = self._validate_mission_plan(name, map_name)
                if error or [s['summary'] for s in revalidated] != [s['summary'] for s in validated]:
                    return error or 'Dữ liệu đích hoặc trạng thái robot đã thay đổi. Hãy gửi lại lệnh.'
            except (OSError, ValueError, KeyError, TypeError):
                return 'Không đọc được bản đồ, địa điểm hoặc lộ trình đã lưu.'
            if self._start_mission_plan(revalidated):
                if len(revalidated) == 1:
                    return f'Đã bắt đầu: {revalidated[0]["summary"]}.'
                return f'Đã bắt đầu chuỗi {len(revalidated)} bước: ' + '; '.join(s['summary'] for s in revalidated) + '.'
            return 'Chưa gửi được lệnh điều khiển. Hãy kiểm tra Nav2, YuMi và trạng thái trên màn hình.'

        target_type = 'lộ trình' if kind == 'route' else 'địa điểm'
        try:
            map_name = get_current_map_name()
            destination = self._resolve_conversation_destination(kind, name, map_name)
            if destination is None:
                return f'Không tìm thấy {target_type} phù hợp duy nhất trên bản đồ hiện tại.'
            label, sequence, _ = destination
            if not confirm_dialog(self, 'Xác nhận điều hướng', f'Chạy tới {target_type}: {label}?'):
                return 'Đã hủy yêu cầu điều hướng.'
            if (self._closing or self._closed or get_current_map_name() != map_name
                    or self._resolve_conversation_destination(kind, name, map_name) != destination):
                return 'Bản đồ hoặc dữ liệu đích đã thay đổi. Hãy gửi lại lệnh.'
            mapping = getattr(self, '_new_map_dialog', None)
            if mapping is not None and mapping.mapping_process is not None:
                return 'Hãy kết thúc tạo bản đồ trước khi điều hướng.'
        except (OSError, ValueError, KeyError, TypeError):
            return 'Không đọc được bản đồ, địa điểm hoặc lộ trình đã lưu.'
        if self._run_waypoint_sequence(sequence):
            return f'Đã gửi yêu cầu điều hướng cho {target_type} {label}.'
        return 'Chưa gửi được yêu cầu điều hướng. Hãy kiểm tra Nav2 và trạng thái trên màn hình.'

    def _run_waypoint_sequence(self, sequence, from_mission=False):
        if self._map_loading:
            self.log('Đang thay bản đồ; hãy chờ hoàn tất và đặt lại vị trí trong RViz.')
            return False
        if self._stop_requested or not self._arbiter or time.monotonic()-self._arbiter_stamp > 1.0 or self._arbiter.get('emergency_stop') or not self._arbiter.get('healthy'):
            self.log('Bộ phân xử vận tốc chưa sẵn sàng hoặc đang khóa dừng.')
            return False
        if self._navigation_busy() or (not from_mission and self._mission_busy()):
            self.log('Đang chạy hoặc chờ hủy; hãy dừng và chờ kết quả trước khi chọn địa điểm mới.')
            return False
        self._waypoints = self._load_waypoints()
        current_map = get_current_map_name()
        if (not isinstance(sequence, list) or not sequence
                or any(not (isinstance(key, str) and key.startswith('__return_here__:'))
                       and resolve_waypoint(self._waypoints, key, current_map) is None
                       for key in sequence)):
            warning_dialog(self, 'Không thể điều hướng',
                                'Lộ trình trống hoặc có địa điểm không thuộc bản đồ hiện tại.')
            return False
        # Keep keys as a list: waypoint names may contain commas.
        self.cancel_navigation()
        if not from_mission:
            self._record_nav_origin()
        if from_mission and self._active_mission_step is not None:
            self._active_mission_step['nav_generation'] = self._navigation_generation
        self._waypoint_queue = list(sequence)
        self._send_next_waypoint()
        return self._nav_pending

    def open_new_waypoint_dialog(self):
        if self._latest_pose is None:
            warning_dialog(self, 'Chưa có vị trí',
                                'Robot chưa có vị trí AMCL. Hãy định vị robot trước khi tạo địa điểm.')
            return
        current_map = get_current_map_name()
        dialog = NewWaypointDialog(self)
        if not dialog.exec():
            return
        if self._latest_pose is None or current_map != get_current_map_name():
            warning_dialog(self, 'Không thể lưu địa điểm',
                                'Bản đồ hoặc vị trí đã thay đổi. Hãy định vị và thử lại.')
            return
        name = dialog.get_name()
        try:
            data, snapshot = load_waypoint_file(self._waypoints_file)
            if (not name or name.startswith('__')
                    or any(name.casefold() == key.casefold() for key in data)):
                raise ValueError('Tên trống, trùng tên hoặc bắt đầu bằng __. Hãy chọn tên khác.')
            pose = self._latest_pose
            data[name] = {
                'id': str(uuid.uuid4()), 'display_name': name,
                'deletable': dialog.get_deletable(), 'map_name': current_map,
                'x': pose.position.x, 'y': pose.position.y, 'z': pose.position.z,
                'qx': pose.orientation.x, 'qy': pose.orientation.y,
                'qz': pose.orientation.z, 'qw': pose.orientation.w,
            }
            self._waypoints, _ = save_waypoint_file(self._waypoints_file, data, snapshot)
        except (OSError, ValueError, UnicodeError) as exc:
            warning_dialog(self, 'Không thể lưu địa điểm', str(exc))
            return
        self._refresh_map_window()
        self.log(f'Đã lưu địa điểm mới: {name}')

    def _send_next_waypoint(self, generation=None):
        if generation is not None and generation != self._navigation_generation:
            return
        if self._stop_requested:
            self._waypoint_queue.clear()
            return
        generation = self._navigation_generation

        if not self._waypoint_queue:
            self.log(
                "[robot] Đã hoàn thành hành trình"
            )
            self._on_mission_nav_finished(generation, succeeded=True)
            return

        target = self._waypoint_queue.pop(0)

        # ============================================================
        # Trường hợp quay lại vị trí lúc ra lệnh
        # ============================================================

        if target.startswith("__return_here__:"):

            try:
                values = target.split(":", 1)[1]
                x, y, qz, qw = map(
                    float,
                    values.split(";")
                )

                waypoint = {
                    "x": x,
                    "y": y,
                    "z": 0.0,
                    "qx": 0.0,
                    "qy": 0.0,
                    "qz": qz,
                    "qw": qw,
                }

                display_name = "vị trí ban đầu"

            except Exception as e:
                self.log(
                    f"Lỗi đọc __return_here__: {e}"
                )
                return

        # ============================================================
        # Waypoint bình thường
        # ============================================================

        else:

            self._waypoints = self._load_waypoints()
            key = resolve_waypoint(self._waypoints, target, get_current_map_name())
            waypoint = self._waypoints.get(key)

            if waypoint is None:
                self.log(
                    f"Không tìm thấy địa điểm: {target}"
                )
                self._on_mission_nav_finished(generation, succeeded=False, reason=f'Không tìm thấy địa điểm: {target}')
                return

            display_name = waypoint.get('display_name', target)

        # ============================================================
        # Kiểm tra Nav2
        # ============================================================

        if not self._nav_client.wait_for_server(
            timeout_sec=1.0
        ):
            self.log(
                "Nav2 chưa sẵn sàng: "
                "/navigate_to_pose không tồn tại"
            )
            self._on_mission_nav_finished(generation, succeeded=False, reason='Nav2 chưa sẵn sàng (/navigate_to_pose).')
            return

        # ============================================================
        # Tạo goal
        # ============================================================

        goal = NavigateToPose.Goal()

        goal.pose.header.frame_id = SETTINGS['map_frame']

        goal.pose.header.stamp = (
            self._ros_node
            .get_clock()
            .now()
            .to_msg()
        )

        # Position
        goal.pose.pose.position.x = float(
            waypoint["x"]
        )

        goal.pose.pose.position.y = float(
            waypoint["y"]
        )

        goal.pose.pose.position.z = float(
            waypoint.get("z", 0.0)
        )

        # Orientation
        goal.pose.pose.orientation.x = float(
            waypoint.get("qx", 0.0)
        )

        goal.pose.pose.orientation.y = float(
            waypoint.get("qy", 0.0)
        )

        goal.pose.pose.orientation.z = float(
            waypoint["qz"]
        )

        goal.pose.pose.orientation.w = float(
            waypoint["qw"]
        )

        self.log(
            f"[robot] Đang đi tới {display_name} | "
            f"x={waypoint['x']:.2f}, "
            f"y={waypoint['y']:.2f}"
        )

        self._nav_pending = True
        self._nav_cancel_requested = False
        try:
            future = self._nav_client.send_goal_async(
                goal,
                feedback_callback=self._nav_feedback_callback
            )
        except Exception as exc:
            self._nav_pending = False
            self._waypoint_queue.clear()
            self.log(f'Lỗi gửi địa điểm: {exc}')
            self._on_mission_nav_finished(generation, succeeded=False, reason=f'Lỗi gửi địa điểm: {exc}')
            return

        future.add_done_callback(
            lambda done: self._nav_goal_response_callback(done, generation)
        )

    def _nav_goal_response_callback(self, future, generation=None):
        self._nav_pending = False
        if generation is None:
            generation = self._navigation_generation

        try:
            goal_handle = future.result()
            if generation != self._navigation_generation:
                if goal_handle.accepted:
                    self._nav_goal_handle = goal_handle
                    goal_handle.get_result_async().add_done_callback(
                        lambda done: self._nav_result_callback(done, generation))
                    goal_handle.cancel_goal_async()
                return

        except Exception as e:
            self.log(
                f"Lỗi gửi mục tiêu Nav2: {e}"
            )
            self._waypoint_queue.clear()
            self._on_mission_nav_finished(generation, succeeded=False, reason=f'Lỗi gửi mục tiêu Nav2: {e}')
            return

        if not goal_handle.accepted:

            self.log(
                "Nav2 từ chối địa điểm"
            )

            self._waypoint_queue.clear()
            self._on_mission_nav_finished(generation, succeeded=False, reason='Nav2 từ chối địa điểm.')
            return

        self._nav_goal_handle = goal_handle

        self.log(
            "Nav2 đã nhận địa điểm"
        )
        self._on_mission_nav_accepted(generation)

        result_future = (
            goal_handle.get_result_async()
        )

        result_future.add_done_callback(
            lambda done: self._nav_result_callback(done, generation)
        )

    def _nav_result_callback(self, future, generation=None):
        if generation is None:
            generation = self._navigation_generation
        if generation != self._navigation_generation:
            try:
                future.result()
                self._nav_goal_handle = None
                self.log('[robot] Mục tiêu đã kết thúc sau yêu cầu hủy.')
            except Exception as exc:
                self.log(f'Chưa xác nhận waypoint dừng: {exc}')
            return

        try:
            wrapped_result = future.result()
            status = wrapped_result.status

        except Exception as e:
            self.log(
                f"Lỗi nhận kết quả Nav2: {e}"
            )

            self._waypoint_queue.clear()
            self._on_mission_nav_finished(generation, succeeded=False, reason=f'Lỗi nhận kết quả Nav2: {e}')
            return

        self._nav_goal_handle = None

        if status == GoalStatus.STATUS_SUCCEEDED:

            self.log(
                "[robot] Đã tới địa điểm"
            )

            # Nếu người dùng yêu cầu nhiều waypoint
            # thì đi điểm tiếp theo.
            QTimer.singleShot(
                300,
                lambda: self._send_next_waypoint(generation)
            )

        elif status == GoalStatus.STATUS_ABORTED:

            if self._active_mission_step is not None and self._active_mission_step.get('nav_generation') == generation:
                self._waypoint_queue.clear()
                self.log('[robot] Điểm hiện tại thất bại (aborted); hủy toàn bộ chuỗi lệnh.')
                self._on_mission_nav_finished(generation, succeeded=False, reason='Điều hướng Nav2 thất bại (aborted).')
            elif self._waypoint_queue and not self._stop_requested:
                self.log('[robot] Điểm hiện tại thất bại (aborted); bỏ qua và đi điểm tiếp theo.')
                QTimer.singleShot(
                    300,
                    lambda: self._send_next_waypoint(generation)
                )
            else:
                self._waypoint_queue.clear()
                self.log('[robot] Điểm hiện tại thất bại (aborted); không còn điểm tiếp theo hoặc đã yêu cầu dừng.')

        elif status == GoalStatus.STATUS_CANCELED:

            self.log(
                "[robot] Điều hướng đã bị hủy"
            )

            self._waypoint_queue.clear()
            self._on_mission_nav_finished(generation, succeeded=False, reason='Điều hướng Nav2 đã bị hủy.')

        else:

            self.log(
                f"[robot] Điều hướng thất bại, "
                f"status={status}"
            )

            self._waypoint_queue.clear()
            self._on_mission_nav_finished(generation, succeeded=False, reason=f'Điều hướng Nav2 thất bại (status={status}).')

    def _nav_feedback_callback(
        self,
        feedback_msg
    ):

        try:
            distance = (
                feedback_msg.feedback
                .distance_remaining
            )

            # Không log từng frame vì sẽ spam.
            # Nếu cần sau này có thể throttle.
            print(
                f"[NAV] Còn {distance:.2f} m"
            )

        except Exception:
            pass

    def cancel_navigation(self):
        self._navigation_generation += 1

        self._waypoint_queue.clear()

        if self._nav_goal_handle is None:
            self.log(
                'Đang chờ phản hồi mục tiêu để hủy.' if getattr(self, '_nav_pending', False)
                else 'Không có mục tiêu điều hướng đang chạy.'
            )
            return

        self.log(
            "[robot] Đang hủy navigation"
        )

        if not getattr(self, '_nav_cancel_requested', False):
            self._nav_cancel_requested = True
            self._nav_goal_handle.cancel_goal_async().add_done_callback(self._waypoint_cancel_response)

    def _waypoint_cancel_response(self, future):
        try:
            if not future.result().goals_canceling:
                self._nav_cancel_requested = False
                self.log('Nav2 chưa nhận hủy mục tiêu; chờ kết quả hoặc nhấn Dừng để thử lại.')
        except Exception as exc:
            self._nav_cancel_requested = False
            self.log(f'Lỗi hủy mục tiêu; chưa xác nhận dừng: {exc}')

    def _navigation_busy(self):
        return (self._nav_goal_handle is not None or getattr(self, '_nav_pending', False)
                or bool(self._waypoint_queue) or self._docking_busy())

    def delete_waypoint(self, key):
        try:
            if self._navigation_busy() or self._mission_busy():
                raise ValueError('Hãy dừng hành trình trước khi xóa địa điểm.')
            data, snapshot = load_waypoint_file(self._waypoints_file)
            reason = deletion_reason(key, data[key])
            if reason:
                raise ValueError(reason)
            refs = route_references(UI_DIRECTORY / 'multi_waypoints.json', key, data[key])
            if refs:
                raise ValueError('Địa điểm đang được sử dụng trong lộ trình: ' + ', '.join(refs))
            label = data[key].get('display_name', key)
            if not confirm_dialog(self, 'Xác nhận xóa', f'Xóa địa điểm {label}?'):
                return False
            del data[key]
            self._waypoints, _ = save_waypoint_file(self._waypoints_file, data, snapshot)
            self._refresh_quick_slots()
            self._refresh_map_window()
            return True
        except (OSError, ValueError, KeyError) as exc:
            warning_dialog(self, 'Không thể xóa', str(exc))
            return False

if __name__ == '__main__':
    # Let Qt close ROS entities before shutting down the ROS context on SIGINT.
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    app = QApplication(sys.argv)
    app.setFont(QFont('Fira Sans', 15))
    window = RobotUI()
    signal.signal(signal.SIGINT, lambda *_: window.close())
    signal.signal(signal.SIGTERM, lambda *_: window.close())
    window.showFullScreen()
    try:
        sys.exit(app.exec())
    finally:
        if rclpy.ok():
            rclpy.shutdown()
