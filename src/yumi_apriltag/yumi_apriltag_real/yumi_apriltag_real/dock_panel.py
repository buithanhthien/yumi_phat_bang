"""Cua so docking: nut DOCK va ba den, chon va luu pre-dock, lai WASD, theo doi tag.

Tu mo cung launch docking (that hoac mo phong). Lo dong thi mo lai:
    ros2 launch yumi_apriltag_real window.launch.py         # robot that
    ros2 launch yumi_apriltag_sim window.launch.py          # mo phong
Doc cung tham so voi dock_node (docking.yaml va cho dan tag), launch truyen vao.
Phan camera, WASD va nhat ky lay tu wasd_view.py. Khac hai diem:
- lenh lai di qua velocity_arbiter (/cmd_vel_sources/teleop), khong phat thang /cmd_vel;
- dang docking thi khoa WASD, muon lai phai huy truoc (nut HUY, Space hoac Esc).
"""
import json
import time
from math import cos, degrees, sin

import tf2_ros
from geometry_msgs.msg import PoseStamped
from PyQt5.QtCore import Qt
from PyQt5.QtWidgets import QComboBox, QHBoxLayout, QLabel, QPushButton, QVBoxLayout
from rclpy.parameter import Parameter
from rclpy.qos import DurabilityPolicy, QoSProfile
from rclpy.time import Time
from std_msgs.msg import String
from std_srvs.srv import Trigger

from yumi_apriltag_real import dock_states, predock_store, wasd_view
from yumi_apriltag_real.dock_geometry import dock_error, standoff, yaw_of
from yumi_apriltag_real.dock_states import LEDS, RESTING
from yumi_apriltag_real.tag_watch import side_and_turn
from yumi_apriltag_real.wasd_view import GREEN, GREY, WasdView


class DockPanel(WasdView):
    TITLE = 'Yumi: docking bằng AprilTag'
    CMD_TOPIC = '/cmd_vel_sources/teleop'
    BANNER_PX = 18
    LOG_TITLE = 'Nhật ký docking và tag (mới nhất ở trên)'

    def __init__(self, node):
        number = Parameter.Type.DOUBLE
        self.tag_map = {k: node.declare_parameter(f'tag_map.{k}', number).value
                        for k in ('x', 'y', 'yaw')}
        if None in self.tag_map.values():
            self.tag_map = None         # robot that chua do cho dan tag: chi dung pre-dock da luu
        self.predock_gap = node.declare_parameter('predock_gap', number).value
        self.poses_file = node.declare_parameter('poses_file', Parameter.Type.STRING).value
        self.state, self.status_text = None, ''
        super().__init__(node)
        history = QoSProfile(depth=30, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        node.create_subscription(String, '/dock/status', self.on_status, history)
        self.start_pub = node.create_publisher(PoseStamped, '/dock/start_from', 1)
        self.start_client = node.create_client(Trigger, '/dock/start')
        self.cancel_client = node.create_client(Trigger, '/dock/cancel')
        self.shown_pub = node.create_publisher(
            PoseStamped, '/dock/predock', QoSProfile(depth=1,
                                                     durability=DurabilityPolicy.TRANSIENT_LOCAL))
        try:
            self.poses = predock_store.load(self.poses_file)
        except ValueError as error:
            self.poses, self.poses_file = {}, None      # khong ghi de len file dang hong
            self.say(f'Không đọc được file pre-dock, tạm thời không lưu: {error}')
        self.fill()

    # ---------- giao dien ----------
    def build(self):
        super().build()
        self.setStyleSheet(self.styleSheet() +
                           'QComboBox{background:#343a43;border:none;border-radius:6px;padding:8px}'
                           'QComboBox QAbstractItemView{background:#171a1f}')
        self.dock_button = self.button('DOCK', self.on_dock)
        self.dock_button.setFixedSize(150, 64)
        row = QHBoxLayout()
        row.addWidget(self.dock_button)
        self.leds = {}
        for name, _, text in LEDS:
            led = self.leds[name] = QLabel()
            led.setFixedSize(34, 34)
            caption = QLabel(text)
            caption.setAlignment(Qt.AlignCenter)
            box = QVBoxLayout()
            box.addWidget(led, 0, Qt.AlignCenter)
            box.addWidget(caption)
            row.addSpacing(10)
            row.addLayout(box)
        self.status = QLabel()
        self.status.setWordWrap(True)
        self.status.setMinimumHeight(76)
        row.addSpacing(14)
        row.addWidget(self.status, 1)

        self.choice = QComboBox()
        self.choice.setFocusPolicy(Qt.NoFocus)
        self.choice.currentIndexChanged.connect(self.on_choice)
        self.save_button = self.button('Lưu chỗ xe đang đứng', self.on_save)
        self.delete_button = self.button('Xóa', self.on_delete)
        pick = QHBoxLayout()
        pick.addWidget(QLabel('Pre-dock'))
        pick.addWidget(self.choice, 1)
        pick.addWidget(self.save_button)
        pick.addWidget(self.delete_button)
        self.page.insertLayout(0, row)
        self.page.insertLayout(1, pick)

    def button(self, text, action):
        button = QPushButton(text)
        button.setFocusPolicy(Qt.NoFocus)               # de Space van la phim dung
        button.setCursor(Qt.PointingHandCursor)
        button.clicked.connect(action)
        self.paint(button, '#343a43')
        return button

    @staticmethod
    def paint(button, color, size=14):
        text = 'white' if button.isEnabled() else '#7d8590'
        button.setStyleSheet(f'background:{color};color:{text};border:none;border-radius:6px;'
                             f'font-weight:bold;font-size:{size}px;padding:8px')

    def say(self, text, clock=None):
        self.log.insertItem(0, f'{clock or time.strftime("%H:%M:%S")}  {text}')

    # ---------- danh sach pre-dock ----------
    def fill(self, select=None):
        """Dien lai danh sach. Biet cho dan tag thi dong 0 la pre-dock chuan tinh tu tag."""
        self.choice.blockSignals(True)
        self.choice.clear()
        if self.tag_map:
            standard = standoff(self.tag_map, self.predock_gap, self.tail)
            self.choice.addItem(f'Chuẩn: {self.describe(standard)}', (None, standard))
        elif not self.poses:
            self.choice.addItem('Chưa có: lái xe tới trước tag rồi bấm Lưu', (None, None))
        for name, pose in self.poses.items():
            self.choice.addItem(f'{name}: {self.describe(pose)}', (name, pose))
            if name == select:
                self.choice.setCurrentIndex(self.choice.count() - 1)
        self.choice.blockSignals(False)
        self.on_choice()

    def describe(self, pose):
        """Tu the so voi cho dan tag da khai, cung cach doc voi bang so ben phai."""
        if self.tag_map is None:
            return f'x {pose["x"]:.2f} m, y {pose["y"]:.2f} m, hướng {degrees(pose["yaw"]):.0f}° trên map'
        pose = dock_error(pose, self.tag_map, self.tail)
        side, turn = side_and_turn(pose)
        return f'đuôi cách tường {pose[0]:.2f} m, lệch {side}, xoay {turn}'

    def pose_message(self, pose):
        msg = PoseStamped()
        msg.header.frame_id = 'map'
        msg.header.stamp = self.node.get_clock().now().to_msg()
        msg.pose.position.x, msg.pose.position.y = pose['x'], pose['y']
        msg.pose.orientation.z = sin(pose['yaw'] / 2)
        msg.pose.orientation.w = cos(pose['yaw'] / 2)
        return msg

    def on_choice(self, *_):
        pose = self.choice.currentData()[1]
        if pose:
            self.shown_pub.publish(self.pose_message(pose))     # mui ten trong RViz

    def on_save(self):
        try:
            t = self.buffer.lookup_transform('map', 'base_link', Time()).transform
        except tf2_ros.TransformException:
            return self.say('Chưa lưu được: AMCL chưa có vị trí xe trên map')
        name = predock_store.next_name(self.poses)
        self.poses[name] = {'x': t.translation.x, 'y': t.translation.y, 'yaw': yaw_of(t.rotation)}
        if self.store():
            self.say(f'Đã lưu {name}: {self.describe(self.poses[name])}')
        self.fill(select=name)

    def on_delete(self):
        name = self.choice.currentData()[0]
        if name:
            del self.poses[name]
            if self.store():
                self.say(f'Đã xóa {name}')
            self.fill()

    def store(self):
        """Ghi xuong file. Ghi khong duoc thi vi tri van dung duoc toi khi tat cua so."""
        try:
            if self.poses_file is None:
                raise OSError('file cũ đang hỏng')
            predock_store.save(self.poses_file, self.poses)
            return True
        except OSError as error:
            self.say(f'Chỉ giữ tạm, không ghi được file pre-dock: {error}')
            return False

    # ---------- docking ----------
    @property
    def busy(self):
        return self.state is not None and self.state not in RESTING

    def on_status(self, msg):
        status = json.loads(msg.data)
        self.state = status['state']
        self.status_text, line = dock_states.describe(status)
        if line:
            self.say(line, status['clock'])

    def on_dock(self):
        if self.busy:
            return self.cancel()
        self.halt()
        name, pose = self.choice.currentData()
        if name:
            self.start_pub.publish(self.pose_message(pose))
        else:
            self.start_client.call_async(Trigger.Request())

    def cancel(self):
        self.cancel_client.call_async(Trigger.Request())

    # ---------- lai tay ----------
    def press(self, name):
        if self.busy:
            self.say('Đang docking nên khóa WASD: bấm HỦY, Space hoặc Esc trước khi lái')
        else:
            super().press(name)

    def keyPressEvent(self, event):
        if self.busy and event.key() in (Qt.Key_Space, Qt.Key_Escape):
            self.cancel()
        elif not (self.busy and event.isAutoRepeat()):
            super().keyPressEvent(event)

    def drive(self):
        if self.busy and self.keys.driving:     # docking duoc bat tu noi khac luc dang lai
            self.halt()
        super().drive()

    def draw(self):
        super().draw()
        ready = self.state is not None and self.start_client.service_is_ready()
        name, pose = self.choice.currentData()
        can_dock = ready and (self.busy or pose is not None)
        self.dock_button.setEnabled(can_dock)
        self.dock_button.setText('HỦY' if self.busy else 'DOCK')
        self.paint(self.dock_button, '#b8332e' if self.busy else GREEN if can_dock else GREY, 24)
        for widget in (self.choice, self.save_button):
            widget.setEnabled(not self.busy)
        self.delete_button.setEnabled(not self.busy and name is not None)
        for button in (self.save_button, self.delete_button):
            self.paint(button, '#343a43')
        lit = dock_states.lit_led(self.state) if ready else None
        for led, color, _ in LEDS:
            self.leds[led].setStyleSheet(
                f'border-radius:17px;border:2px solid {color};'
                f'background:{color if led == lit else "#20242a"}')
        self.status.setText(self.status_text if ready else 'Chưa nối được với node docking')
        if self.busy:
            self.mode.setText('ĐANG DOCKING, khóa WASD.\nHỦY, Space hoặc Esc để dừng xe')


def main():
    wasd_view.main(DockPanel, 'dock_panel')


if __name__ == '__main__':
    main()
