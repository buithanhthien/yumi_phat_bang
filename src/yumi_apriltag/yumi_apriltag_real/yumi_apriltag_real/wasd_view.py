"""Cua so theo doi camera co thay AprilTag hay khong, va lai Yumi bang WASD.

    ros2 run yumi_apriltag_real tag_view        # mac dinh CHI XEM, khong gui lenh chay
Muon lai thi dat tham so cmd_topic. Mo phong dat /cmd_vel; cua so docking (dock_panel.py) dat
/cmd_vel_sources/teleop. Tren robot that khong dat /cmd_vel: chi velocity_arbiter duoc phat topic do.
Cach lai giong dock_shape_sim: GIU phim de chay, nha phim thi giam toc roi dung.
Bon nut W/A/S/D tren cua so cung GIU duoc bang chuot.
"""
import signal
import sys
import time
from functools import partial

import rclpy
import tf2_ros
from apriltag_msgs.msg import AprilTagDetectionArray
from geometry_msgs.msg import Twist
from PyQt5.QtCore import QEvent, QPointF, Qt, QTimer
from PyQt5.QtGui import QColor, QImage, QPainter, QPen, QPixmap, QPolygonF
from PyQt5.QtWidgets import (QApplication, QGridLayout, QHBoxLayout, QLabel, QListWidget,
                             QPushButton, QVBoxLayout, QWidget)
from rclpy.qos import qos_profile_sensor_data
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import CameraInfo, Image

from yumi_apriltag_real.tag_watch import TagWatch, side_and_turn
from yumi_apriltag_real.teleop_control import KeyDrive, TeleopControl

KEYS = {Qt.Key_W: 'W', Qt.Key_A: 'A', Qt.Key_S: 'S', Qt.Key_D: 'D'}
IMAGE_FORMATS = {'rgb8': QImage.Format_RGB888, 'bgr8': QImage.Format_BGR888}
GREEN, RED, GREY = '#1f8a4c', '#b8332e', '#5b6470'
BANNERS = {'WAIT': ('ĐANG CHỜ CAMERA', GREY), 'STALE': ('KHÔNG CÓ DỮ LIỆU CAMERA', GREY),
           'SEEN': ('THẤY TAG', GREEN), 'LOST': ('MẤT TAG', RED)}


class WasdView(QWidget):
    TITLE = 'Yumi: theo dõi AprilTag'
    CMD_TOPIC = ''              # rong = chi xem
    BANNER_PX = 26
    LOG_TITLE = 'Nhật ký mỗi lần thấy hoặc mất tag'

    def __init__(self, node):
        super().__init__()
        self.node = node
        param = node.declare_parameter
        self.tail = param('tail_offset', 0.5).value      # base_link -> mep duoi (m)
        half = param('tag_half_width', 0.0625).value, param('tag_edge', 0.10).value / 2
        self.buffer = tf2_ros.Buffer()
        self.listener = tf2_ros.TransformListener(self.buffer, node)
        # Khung de nho vi tri tag. Chua co odom (chi chay camera) thi dat la base_link.
        self.watcher = TagWatch(self.buffer, self.tail, half, param('fixed_frame', 'odom').value,
                                param('tag_frame', 'dock_tag').value)
        topic = param('cmd_topic', self.CMD_TOPIC).value
        self.cmd = node.create_publisher(Twist, topic, 1) if topic else None
        self.keys = KeyDrive(TeleopControl(max_linear=param('max_linear', 0.15).value,
                                           max_angular=param('max_angular', 0.50).value), self.publish)
        node.create_subscription(AprilTagDetectionArray, '/detections', self.watcher.on_detections,
                                 qos_profile_sensor_data)
        node.create_subscription(Image, '/camera/camera/color/image_raw', self.on_image,
                                 qos_profile_sensor_data)
        node.create_subscription(CameraInfo, '/camera/camera/color/camera_info', self.watcher.on_info,
                                 qos_profile_sensor_data)
        self.image, self.fresh = None, False    # fresh: co anh moi chua ve
        self.build()
        self.timer = QTimer(self)
        self.timer.setTimerType(Qt.PreciseTimer)
        self.timer.timeout.connect(self.tick)
        self.timer.start(50)

    # ---------- giao dien ----------
    def build(self):
        self.setWindowTitle(self.TITLE)
        self.setFocusPolicy(Qt.StrongFocus)
        self.setAttribute(Qt.WA_InputMethodEnabled, False)      # bo go tieng Viet khong an phim
        self.setStyleSheet('QWidget{background:#20242a;color:#e8eaed;font-size:14px}'
                           'QListWidget{background:#171a1f;border:1px solid #3a4049}')
        self.banner = QLabel()
        self.banner.setAlignment(Qt.AlignCenter)
        self.reason = QLabel('')
        self.reason.setAlignment(Qt.AlignCenter)
        self.view = QLabel('chưa có ảnh camera')
        self.view.setFixedSize(636, 360)
        self.view.setAlignment(Qt.AlignCenter)
        pose = QGridLayout()
        self.values = {}
        for row, (key, text) in enumerate((('dist', 'Đuôi xe cách tường'),
                                           ('lat', 'Lệch ngang so với tag'),
                                           ('yaw', 'Xe xoay so với hướng thẳng'),
                                           ('speed', 'Lệnh đang gửi'))):
            self.values[key] = QLabel('–')
            self.values[key].setStyleSheet('font-size:18px;font-weight:bold')
            if key == 'speed' and self.cmd is None:
                continue                                # chi xem thi khong co lenh nao de hien
            pose.addWidget(QLabel(text), row, 0)
            pose.addWidget(self.values[key], row, 1)
        pad = QGridLayout()
        self.caps = {}
        for name, text, row, col in (('W', 'W\nTIẾN', 0, 1), ('A', 'A\nQUAY TRÁI', 1, 0),
                                     ('S', 'S\nLÙI', 1, 1), ('D', 'D\nQUAY PHẢI', 1, 2)):
            cap = self.caps[name] = QPushButton(text)
            cap.setMinimumSize(92, 56)
            cap.setFocusPolicy(Qt.NoFocus)              # de Space van la phim dung
            cap.setCursor(Qt.PointingHandCursor)
            cap.pressed.connect(partial(self.press, name))
            cap.released.connect(partial(self.release, name))   # ke ca khi keo chuot ra ngoai
            cap.setVisible(self.cmd is not None)
            pad.addWidget(cap, row, col)
        self.mode = QLabel()
        self.mode.setAlignment(Qt.AlignCenter)
        self.mode.setWordWrap(True)
        side = QVBoxLayout()
        side.addLayout(pose)
        side.addStretch(1)
        side.addLayout(pad)
        side.addWidget(self.mode)
        top = QHBoxLayout()
        top.addWidget(self.view)
        top.addLayout(side)
        self.log = QListWidget()
        self.log.setFocusPolicy(Qt.NoFocus)
        self.log.setMinimumHeight(150)
        page = self.page = QVBoxLayout(self)
        page.addWidget(self.banner)
        page.addWidget(self.reason)
        page.addLayout(top)
        self.copy_button = QPushButton('Sao chép toàn bộ')
        self.copy_button.setFocusPolicy(Qt.NoFocus)
        self.copy_button.setCursor(Qt.PointingHandCursor)
        self.copy_button.setStyleSheet('background:#343a43;border:none;border-radius:6px;padding:6px 12px')
        self.copy_button.clicked.connect(self.copy_log)
        title = QHBoxLayout()
        title.addWidget(QLabel(self.LOG_TITLE), 1)
        title.addWidget(self.copy_button)
        page.addLayout(title)
        page.addWidget(self.log)
        self.show_banner(*BANNERS['WAIT'])

    def copy_log(self):
        """Chep het nhat ky vao clipboard, cu truoc moi sau. Dong cua so thi clipboard co the mat."""
        rows = range(self.log.count() - 1, -1, -1)
        QApplication.clipboard().setText('\n'.join(self.log.item(i).text() for i in rows))
        self.copy_button.setText(f'Đã sao chép {len(rows)} dòng')
        QTimer.singleShot(2000, lambda: self.copy_button.setText('Sao chép toàn bộ'))

    def show_banner(self, text, color):
        self.banner.setText(text)
        self.banner.setStyleSheet(
            f'background:{color};color:white;font-size:{self.BANNER_PX}px;'
            'font-weight:bold;padding:8px')

    # ---------- ban phim va chuot ----------
    def press(self, name):
        if self.cmd is not None:
            self.keys.press(name)

    def release(self, name):
        self.keys.release(name)

    def keyPressEvent(self, event):
        name = KEYS.get(event.key())
        if event.key() in (Qt.Key_Space, Qt.Key_Escape):
            self.halt()
        elif name and not event.isAutoRepeat():
            self.press(name)

    def keyReleaseEvent(self, event):
        if not event.isAutoRepeat():
            self.release(KEYS.get(event.key()))

    def halt(self):
        self.keys.halt()

    def changeEvent(self, event):
        if (event.type() == QEvent.ActivationChange and not self.isActiveWindow()
                and self.keys.driving):
            self.halt()             # dang lai ma chuyen sang cua so khac thi xe phai dung
        super().changeEvent(event)

    def closeEvent(self, event):
        if self.keys.driving:
            self.halt()
        super().closeEvent(event)

    def publish(self, v, w):
        if self.cmd is not None and rclpy.ok():
            msg = Twist()
            msg.linear.x, msg.angular.z = float(v), float(w)
            self.cmd.publish(msg)

    # ---------- du lieu ROS ----------
    def on_image(self, msg):
        if msg.encoding in IMAGE_FORMATS:
            self.watcher.camera_frame = msg.header.frame_id
            self.image = QImage(bytes(msg.data), msg.width, msg.height, msg.step,
                                IMAGE_FORMATS[msg.encoding]).copy()
            self.fresh = True

    # ---------- vong lap 20 Hz ----------
    def tick(self):
        for _ in range(20):         # xu ly het ban tin dang cho
            rclpy.spin_once(self.node, timeout_sec=0.0)
        self.drive()
        self.watch()
        self.draw()

    def drive(self):
        self.keys.tick()

    def watch(self):
        sight = self.watcher.look()
        self.show_banner(*BANNERS[sight.state])
        self.reason.setText('camera hoặc mô phỏng đã dừng, hoặc máy đang chạy quá chậm'
                            if sight.state == 'STALE' else sight.reason)
        if sight.pose:
            self.values['dist'].setText(f'{sight.pose[0]:.2f} m')
            side, turn = side_and_turn(sight.pose)
            self.values['lat'].setText(side)
            self.values['yaw'].setText(turn)
        if sight.news:
            line = f'{time.strftime("%H:%M:%S")}  {sight.news}'
            self.log.insertItem(0, line)
            self.node.get_logger().info(line)

    def draw(self):
        if self.fresh:
            self.fresh = False
            picture = QPixmap.fromImage(self.image)
            info = self.watcher.info
            if self.watcher.seen and info:
                # Goc tag tinh theo anh lon, con anh hien o day co the la ban thu nho.
                scale = picture.width() / info.width
                painter = QPainter(picture)
                painter.scale(scale, scale)
                painter.setPen(QPen(QColor('#36d17c'), 4))
                for corners in self.watcher.corners:
                    painter.drawPolygon(QPolygonF([QPointF(*point) for point in corners]))
                painter.end()
            self.view.setPixmap(picture.scaled(self.view.size(), Qt.KeepAspectRatio,
                                               Qt.SmoothTransformation))
        for name, cap in self.caps.items():
            color = GREEN if name in self.keys.control.keys else '#343a43'
            cap.setStyleSheet(f'background:{color};border:none;border-radius:6px;font-weight:bold')
        self.values['speed'].setText(
            f'{self.keys.control.linear:+.2f} m/s, {self.keys.control.angular:+.2f} rad/s')
        if self.cmd is None:
            self.mode.setText('CHỈ XEM: cửa sổ này không gửi lệnh chạy')
        elif not self.cmd.get_subscription_count():
            self.mode.setText(f'Chưa nối được với xe (không ai nhận {self.cmd.topic_name})')
        elif self.isActiveWindow():
            self.mode.setText('GIỮ phím W A S D, hoặc GIỮ chuột trên nút.\nNhả là dừng. Space hoặc Esc: dừng ngay')
        else:
            self.mode.setText('BẤM VÀO CỬA SỔ NÀY ĐỂ LÁI')


def main(window_class=WasdView, name='tag_view'):
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node(name)
    app = QApplication(sys.argv[:1])
    window = window_class(node)
    window.show()

    def stop(*_):
        window.close()
        app.quit()

    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGTERM, stop)
    app.exec_()
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
