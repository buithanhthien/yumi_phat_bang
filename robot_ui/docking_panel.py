"""Cột Docking của giao diện robot: DOCK/HỦY và ba đèn, pre-dock, camera, lái WASD.

Mở bằng nút Docking dưới "Tắt Nav2 và RViz". Cột này thay chỗ cột Điểm nhanh, phần còn lại của giao diện giữ
nguyên. Nav2, AMCL và bản đồ dùng chung với giao diện; ở đây chỉ bật thêm camera và node docking
(docking_command trong robot_config.json). Xe docking theo các bước nào: xem README của yumi_apriltag_real.
"""
import os
import signal
import time
from functools import partial
from math import degrees
from pathlib import Path

import yaml
from ament_index_python.packages import get_package_share_directory
from PyQt6.QtCore import QEvent, QPointF, Qt, QTimer, pyqtSignal
from PyQt6.QtGui import QColor, QImage, QKeySequence, QPainter, QPen, QPixmap, QPolygonF, QShortcut
from PyQt6.QtWidgets import (QApplication, QComboBox, QGridLayout, QHBoxLayout, QLabel, QListView,
                             QPushButton, QVBoxLayout, QWidget)

from yumi_apriltag_real import dock_states, predock_store, settings
from yumi_apriltag_real.dock_geometry import dock_error, standoff
from yumi_apriltag_real.tag_watch import side_and_turn
from yumi_apriltag_real.teleop_control import KeyDrive, TeleopControl

from config import SOURCE_PATH, robot_command, shell_source_workspace
from docking_ros import DockingLink
from mapping_process import MappingProcess, stop_previous_launch
from startup_style import repolish
from ui_utils import confirm_dialog

KEYS = {Qt.Key.Key_W: 'W', Qt.Key.Key_A: 'A', Qt.Key.Key_S: 'S', Qt.Key.Key_D: 'D'}
IMAGE_FORMATS = {'rgb8': QImage.Format.Format_RGB888, 'bgr8': QImage.Format.Format_BGR888}
BANNERS = {'OFF': 'CAMERA ĐANG TẮT', 'WAIT': 'ĐANG CHỜ CAMERA', 'STALE': 'CAMERA NGỪNG GỬI ẢNH',
           'SEEN': 'THẤY TAG', 'LOST': 'MẤT TAG'}


class DockingProcess(MappingProcess):
    """Launch camera và node docking. D435i cần vài giây mới tắt hẳn: xin tắt trước, quá GRACE mới ép."""
    GRACE = 12.0                # launch tự ép dần từng node trong 10 giây, để nó làm xong đã
    asked = None                # lúc xin tắt

    def ask_stop(self):
        if self.asked is None:
            self.asked = time.monotonic()
            try:
                os.killpg(self.group_id, signal.SIGINT)
            except ProcessLookupError:
                pass

    def stopped(self):
        if self.poll() is None and time.monotonic() - self.asked < self.GRACE:
            return False
        self.stop()
        return True

    def errors(self):
        """Ba dòng báo lỗi cuối cùng mà launch đã in, không lấy phần in ra trong lúc tắt."""
        self.output.seek(0)
        text = self.output.read().decode('utf-8', errors='replace').split('was required: shutting down')[0]
        found = [line.split(", cmd '")[0] for line in text.splitlines() if 'error' in line.lower()]
        return '\n'.join(found[-3:]) or text[-300:].strip()


class PredockList(QComboBox):
    """Danh sách bấm được bằng ngón tay. Style của giao diện làm mất mũi tên xổ xuống nên tự vẽ lại."""

    def __init__(self):
        super().__init__()
        self.setObjectName('dock-choice')
        self.setView(QListView())                       # có QListView thì các dòng mới cao theo style
        self.setFocusPolicy(Qt.FocusPolicy.NoFocus)

    def paintEvent(self, event):
        super().paintEvent(event)
        painter = QPainter(self)
        painter.setRenderHint(QPainter.RenderHint.Antialiasing)
        painter.setPen(QPen(QColor('#21409a' if self.isEnabled() else '#8b9bb2'), 2.4))
        x, y = self.width() - 24, self.height() / 2
        painter.drawPolyline(QPolygonF([QPointF(x - 7, y - 3), QPointF(x, y + 4), QPointF(x + 7, y - 3)]))


class DockingPanel(QWidget):
    WIDTH = 430
    predock_changed = pyqtSignal(object)        # (x, y, yaw) của pre-dock đang chọn, None là không vẽ

    def __init__(self, parent, log, map_name, refusal, stop_requested):
        """refusal() trả về lý do chưa được DOCK ('' nếu được); stop_requested() là True khi đang DỪNG."""
        super().__init__(parent)
        self.log, self.map_name, self.refusal, self.stop_requested = log, map_name, refusal, stop_requested
        share = Path(get_package_share_directory('yumi_apriltag_real')) / 'config'
        measured = settings.load(share / 'measured.yaml')
        docking = yaml.safe_load((share / 'docking.yaml').read_text(encoding='utf-8'))
        self.predock_gap = docking['/**']['ros__parameters']['predock_gap']
        view = settings.view_params(measured)
        self.tail = view['tail_offset']
        self.tag_map = ({k: measured['tag'][f'map_{k}'] for k in ('x', 'y', 'yaw')}
                        if settings.on_map(measured) else None)     # None: chưa đo chỗ dán tag trên map
        self.poses_file, self.poses, self.shown_map = settings.poses_file(share / 'measured.yaml'), {}, None
        self.process, self.wanted, self.nav2_on = None, False, False
        self.status_text, self.lines = '', []
        self.link = DockingLink(self.tail, (view['tag_half_width'], view['tag_edge'] / 2))
        self.keys, self.keyboard = KeyDrive(TeleopControl(), self.link.drive), None
        self.build()
        self.timer = QTimer(self)
        self.timer.setTimerType(Qt.TimerType.PreciseTimer)
        self.timer.timeout.connect(self.tick)
        self.timer.start(50)

    # ---------- giao diện ----------
    def build(self):
        self.setObjectName('dock-panel')
        self.setAttribute(Qt.WidgetAttribute.WA_StyledBackground, True)
        self.setFocusPolicy(Qt.FocusPolicy.StrongFocus)
        self.setFixedWidth(self.WIDTH)
        page = QVBoxLayout(self)
        page.setContentsMargins(16, 20, 16, 16)
        page.setSpacing(8)

        self.dock_button = self.button('DOCK', 'dock-btn', self.on_dock)
        self.dock_button.setFixedSize(150, 72)
        top = QHBoxLayout()
        top.setSpacing(4)
        top.addWidget(self.dock_button)
        self.leds = {}
        for name, _, text in dock_states.LEDS:
            led = self.leds[name] = QLabel()
            led.setFixedSize(34, 34)
            box = QVBoxLayout()
            box.setSpacing(2)
            box.addWidget(led, 0, Qt.AlignmentFlag.AlignHCenter)
            box.addWidget(self.label(text, 'dock-caption', center=True))
            top.addLayout(box, 1)
        page.addWidget(self.label('Docking', 'dock-title'))
        page.addLayout(top)
        self.status = self.label('', 'dock-status')
        self.status.setMinimumHeight(104)
        self.status.setAlignment(Qt.AlignmentFlag.AlignTop)
        page.addWidget(self.status)

        self.choice = PredockList()
        self.choice.currentIndexChanged.connect(self.on_choice)
        page.addWidget(self.choice)
        self.save_button = self.button('Lưu chỗ xe đang đứng', 'dock-save', self.on_save)
        self.delete_button = self.button('Xóa', 'dock-delete', self.on_delete)
        row = QHBoxLayout()
        row.setSpacing(8)
        row.addWidget(self.save_button, 1)
        row.addWidget(self.delete_button)
        page.addLayout(row)

        self.banner = self.label('', 'dock-banner', center=True)
        page.addWidget(self.banner)
        self.view = self.label('', 'dock-view', center=True)
        self.view.setFixedSize(self.WIDTH - 32, 225)
        page.addWidget(self.view)
        self.reason = self.label('', 'dock-caption', center=True)
        page.addWidget(self.reason)

        numbers = QGridLayout()
        numbers.setSpacing(2)
        self.values = {}
        for column, (key, text) in enumerate((('gap', 'Đuôi cách tường'), ('side', 'Lệch ngang'),
                                              ('turn', 'Góc xoay'))):
            self.values[key] = self.label('–', 'dock-value', center=True)
            numbers.addWidget(self.label(text, 'dock-caption', center=True), 0, column)
            numbers.addWidget(self.values[key], 1, column)
        page.addLayout(numbers)
        page.addStretch(1)

        pad = QGridLayout()
        pad.setSpacing(6)
        self.caps = {}
        for name, text, row, column in (('W', 'W\nTiến', 0, 1), ('A', 'A\nQuay trái', 1, 0),
                                        ('S', 'S\nLùi', 1, 1), ('D', 'D\nQuay phải', 1, 2)):
            cap = self.caps[name] = self.button(text, 'dock-key')
            cap.pressed.connect(partial(self.press, name))
            cap.released.connect(partial(self.release, name))       # kể cả khi kéo ngón tay ra ngoài nút
            pad.addWidget(cap, row, column)
        page.addLayout(pad)
        self.hint = self.label('', 'dock-caption', center=True)
        self.hint.setMinimumHeight(40)
        page.addWidget(self.hint)
        self.copy_button = self.button('Sao chép nhật ký', 'dock-small', self.copy_log)
        self.power_button = self.button('Bật camera', 'dock-small', self.on_power)
        row = QHBoxLayout()
        row.setSpacing(8)
        row.addWidget(self.copy_button, 1)
        row.addWidget(self.power_button, 1)
        page.addLayout(row)
        # Phím dừng luôn thắng, kể cả khi vừa bấm chuột vào một nút khác của giao diện.
        self.stop_keys = [QShortcut(QKeySequence(key), self, self.on_stop_key)
                          for key in (Qt.Key.Key_Space, Qt.Key.Key_Escape)]
        self.hide()

    @staticmethod
    def label(text, name, center=False):
        label = QLabel(text)
        label.setObjectName(name)
        label.setWordWrap(True)
        if center:
            label.setAlignment(Qt.AlignmentFlag.AlignCenter)
        return label

    @staticmethod
    def button(text, name, action=None):
        button = QPushButton(text)
        button.setObjectName(name)
        button.setFocusPolicy(Qt.FocusPolicy.NoFocus)
        if action:
            button.clicked.connect(lambda: action())
        return button

    @staticmethod
    def mark(widget, name, value):
        """Đổi thuộc tính mà startup_style.py dùng để tô màu."""
        if widget.property(name) != value:
            widget.setProperty(name, value)
            repolish(widget)

    def set_open(self, opened):
        """Mở hoặc đóng cột. Đóng cột thì docking đang chạy vẫn chạy tiếp, chỉ thôi nhận ảnh."""
        self.halt()
        self.setVisible(opened)
        self.link.watch_camera(opened)
        if opened:
            self.wanted = True
            self.setFocus()                     # để WASD không gõ vào ô chat
            self.reload()
        else:
            self.predock_changed.emit(None)

    def say(self, text, clock=None):
        self.lines.append(f'{clock or time.strftime("%H:%M:%S")}  {text}')
        self.log(f'[docking] {text}')

    def copy_log(self):
        QApplication.clipboard().setText('\n'.join(self.lines))
        self.copy_button.setText(f'Đã chép {len(self.lines)} dòng')
        QTimer.singleShot(2000, lambda: self.copy_button.setText('Sao chép nhật ký'))

    # ---------- bật tắt camera và node docking ----------
    def check(self):
        """Giao diện gọi mỗi 0,5 s: camera và node docking bật theo Nav2 và tắt theo Nav2."""
        self.nav2_on = settings.nav2_running()
        if self.process is not None:
            if self.process.asked is not None:
                if self.process.stopped():
                    self.process = None
                    self.say('Đã tắt camera và node docking')
            elif self.process.poll() is not None:
                self.wanted = False
                self.say('Camera và node docking tự thoát. Sửa xong thì bấm Bật camera. Lỗi:\n' + self.process.errors())
                self.process.stop()
                self.process = None
            elif not self.nav2_on:
                self.stop_process()
        elif (self.wanted and self.isVisible() and self.nav2_on
              and self.link.amcl_ready                  # mở cùng lúc với Nav2 thì Nav2 dễ treo giữa chừng
              and not settings.dock_node_running()):
            self.process = DockingProcess(shell_source_workspace(robot_command('docking_command')))
            self.say('Đang bật camera và node docking')
        if self.isVisible() and self.map_name() != self.shown_map:
            self.reload()

    def stop_process(self):
        """Tắt camera và node docking, không chờ. Chỉ gọi khi xe không còn đang docking."""
        if self.process is not None and self.process.asked is None:
            self.process.ask_stop()
            self.say('Đang tắt camera và node docking')

    def stop_leftover(self):
        """Giao diện lần trước bị tắt ngang (vd. nút Stop của VS Code) thì camera và node docking còn chạy."""
        try:
            found = stop_previous_launch(SOURCE_PATH, 'yumi_apriltag_real', 'docking_real.launch.py')
            self.say('Đang tắt camera và node docking còn lại từ lần mở giao diện trước' if found else
                     'Camera và node docking được bật từ một terminal khác, hãy tắt ở đó')
        except (OSError, RuntimeError) as error:
            self.say(f'Không tắt được camera và node docking: {error}')

    def on_power(self):
        if self.process is None and self.link.ready:
            self.wanted = False
            self.stop_leftover()
        else:
            self.wanted = self.process is None
            self.stop_process()

    def shutdown(self):
        self.halt()
        self.timer.stop()
        self.stop_process()
        while self.process is not None and not self.process.stopped():
            time.sleep(0.1)
        self.process = None
        self.link.shutdown()

    # ---------- danh sách pre-dock ----------
    def reload(self, select=None):
        """Đọc lại file (cửa sổ docking cũ ghi chung file này) và chỉ hiện pre-dock của map đang dùng."""
        try:
            self.poses, self.readable = predock_store.load(self.poses_file), True
        except ValueError as error:
            self.poses, self.readable = {}, False       # không ghi đè lên file đang hỏng
            self.say(f'Không đọc được file pre-dock nên tạm không lưu được: {error}')
        self.fill(select)

    def fill(self, select=None):
        select = select or (self.choice.currentData() or (None,))[0]
        here = self.shown_map = self.map_name()
        self.choice.blockSignals(True)
        self.choice.clear()
        if self.tag_map:
            standard = standoff(self.tag_map, self.predock_gap, self.tail)
            self.choice.addItem(f'Chuẩn: {self.describe(standard)}', (None, standard))
        for name, pose in self.poses.items():
            if pose.get('map', here) == here:
                self.choice.addItem(f'{name}: {self.describe(pose)}', (name, pose))
                if name == select:
                    self.choice.setCurrentIndex(self.choice.count() - 1)
        if not self.choice.count():
            self.choice.addItem('Chưa có pre-dock cho map này', (None, None))
        others = sum(pose.get('map', here) != here for pose in self.poses.values())
        if others:                              # chỉ để biết, không bấm được
            self.choice.addItem(f'(đang ẩn {others} pre-dock của map khác)', (None, None))
            self.choice.model().item(self.choice.count() - 1).setEnabled(False)
        self.choice.blockSignals(False)
        self.on_choice()

    def describe(self, pose):
        if self.tag_map is None:
            text = f'x {pose["x"]:.2f}, y {pose["y"]:.2f}, hướng {degrees(pose["yaw"]):.0f}°'
        else:
            error = dock_error(pose, self.tag_map, self.tail)
            side, turn = side_and_turn(error)
            text = f'cách tường {error[0]:.2f} m, lệch {side}, xoay {turn}'
        return text

    def on_choice(self, *_):
        pose = self.choice.currentData()[1]
        self.predock_changed.emit((pose['x'], pose['y'], pose['yaw']) if pose and self.isVisible() else None)
        if pose:
            self.link.show_predock(pose)

    def on_save(self):
        pose, here = self.link.robot_on_map(), self.map_name()
        if pose is None or not here:
            return self.say('Chưa lưu được: AMCL chưa định vị được xe trên bản đồ')
        self.reload()
        name = predock_store.next_name(self.poses)
        self.poses[name] = {**pose, 'map': here}
        if self.store():
            self.say(f'Đã lưu {name}: {self.describe(pose)}, map {here}')
        self.fill(select=name)

    def on_delete(self):
        name = self.choice.currentData()[0]
        if name and confirm_dialog(self.window(), 'Xác nhận xóa', f'Xóa pre-dock {name}?'):
            self.reload()
            if self.poses.pop(name, None) and self.store():
                self.say(f'Đã xóa {name}')
            self.fill()

    def store(self):
        """Ghi xuống file. Ghi không được thì vị trí vẫn dùng được tới khi đóng cột."""
        try:
            if not self.readable:
                raise OSError('file cũ đang hỏng')
            predock_store.save(self.poses_file, self.poses)
            return True
        except OSError as error:
            self.say(f'Chỉ giữ tạm, không ghi được file pre-dock: {error}')
            return False

    def claim(self, name, pose):
        """Pre-dock lưu bằng cửa sổ cũ không ghi map: hỏi một lần rồi ghi thêm tên map vào."""
        here = self.map_name()
        if not confirm_dialog(self.window(), f'{name} thuộc map {here}?',
                              f'{name} được lưu từ trước nên không ghi tên map. Bạn nhìn mũi tên {name} trên '
                              f'bản đồ: nếu nó nằm đúng chỗ trước tag thì bấm Xác nhận, lần sau sẽ không hỏi nữa.'):
            return False
        pose['map'] = here
        self.store()
        return True

    # ---------- docking ----------
    @property
    def busy(self):
        return self.link.busy

    def on_status(self, status):
        self.status_text, line = dock_states.describe(status)
        if line:
            self.say(line, status['clock'])

    def on_dock(self):
        if self.busy:
            return self.link.cancel()
        name, pose = self.choice.currentData()
        refused = self.refusal()
        if not refused and name and 'map' not in pose:
            if not self.claim(name, pose):
                return
            refused = self.refusal()            # trong lúc hỏi mọi thứ có thể đã đổi
        if refused:
            return self.say('Chưa docking: ' + refused)
        self.halt()
        self.link.start(pose if name else None)

    # ---------- lái tay ----------
    def key(self, event, down):
        """Phím từ cửa sổ chính chuyển tới. True nếu là phím lái."""
        name = KEYS.get(event.key())
        if name and not event.isAutoRepeat():
            self.press(name) if down else self.release(name)
        return name is not None

    def press(self, name):
        if self.busy:
            self.say('Đang docking nên khóa WASD: bấm HỦY, Space hoặc Esc trước khi lái')
        elif self.stop_requested():
            self.say('Đang DỪNG: bấm Cho phép chạy lại trước khi lái')
        else:
            self.keyboard = QApplication.focusWidget()
            self.keys.press(name)

    def interrupted(self):
        """Đang lái mà ô nhập chữ, danh sách xổ xuống... chen vào nhận phím thì lúc nhả phím ở đây không hay biết."""
        return self.keys.driving and (QApplication.focusWidget() is not self.keyboard
                                      or QApplication.activePopupWidget() is not None)

    def release(self, name):
        self.keys.release(name)

    def halt(self):
        """Dừng lái tay. Đang không lái thì không gửi gì, để nguồn lệnh khác chạy bình thường."""
        if self.keys.driving:
            self.keys.halt()

    def on_stop_key(self):
        if self.busy:
            self.link.cancel()
        self.halt()

    def event(self, event):
        if event.type() == QEvent.Type.WindowDeactivate:
            self.halt()                         # mở hộp thoại hay cửa sổ khác thì xe phải dừng
        return super().event(event)

    # ---------- vòng lặp 20 Hz ----------
    def tick(self):
        if self.busy or self.interrupted():     # docking có thể được bật từ nơi khác
            self.halt()
        self.keys.tick()
        while not self.link.news.empty():
            self.on_status(self.link.news.get())
        sight = self.link.watcher.look()
        if sight.news and (self.isVisible() or self.busy):
            self.say(sight.news)
        if self.isVisible():
            self.draw(sight)

    def draw(self, sight):
        ready, busy = self.link.ready, self.busy
        name, pose = self.choice.currentData()
        self.dock_button.setEnabled(ready and (busy or (self.nav2_on and pose is not None)))
        self.dock_button.setText('HỦY' if busy else 'DOCK')
        self.mark(self.dock_button, 'busy', busy)
        self.choice.setEnabled(not busy)
        self.save_button.setEnabled(not busy and self.nav2_on)
        self.delete_button.setEnabled(not busy and name is not None)
        lit = dock_states.lit_led(self.link.state) if ready else None
        for led, color, _ in dock_states.LEDS:
            self.mark(self.leds[led], 'lit', led == lit)
            style = f'border-radius: 17px; border: 3px solid {color}; background: {color if led == lit else "white"};'
            if self.leds[led].styleSheet() != style:
                self.leds[led].setStyleSheet(style)
        self.status.setText(self.situation(ready))

        starting = self.process is not None and self.process.asked is None
        state = 'OFF' if not (ready or starting) else 'WAIT' if starting and not ready else sight.state
        self.banner.setText(BANNERS[state])
        self.mark(self.banner, 'sight', state)
        self.reason.setText(sight.reason if state == 'LOST' else '')
        self.draw_camera(state)
        for key in self.values:
            self.values[key].setText('–')
        if state in ('SEEN', 'LOST') and sight.pose:
            side, turn = side_and_turn(sight.pose)
            for key, text in (('gap', f'{sight.pose[0]:.2f} m'), ('side', side), ('turn', turn)):
                self.values[key].setText(text)

        control = self.keys.control
        for key, cap in self.caps.items():
            self.mark(cap, 'held', key in control.keys)
            cap.setEnabled(not busy)
        if busy:
            hint = 'Đang docking, khóa WASD. HỦY, Space hoặc Esc để dừng xe'
        elif not self.link.teleop.get_subscription_count():
            hint = 'Chưa lái được: xe chưa bật (bấm Bật Nav2 và RViz)'
        elif self.keys.driving:
            hint = f'Đang gửi {control.linear:+.2f} m/s, {control.angular:+.2f} rad/s'
        else:
            hint = 'GIỮ nút hoặc phím W A S D để chạy, nhả là dừng. Space hoặc Esc: dừng ngay'
        self.hint.setText(hint)
        stopping = self.process is not None and not starting
        self.power_button.setText('Đang tắt…' if stopping else 'Tắt camera' if starting or ready else 'Bật camera')
        self.power_button.setEnabled(not busy and not stopping)

    def situation(self, ready):
        """Câu trong khung trạng thái."""
        if ready:
            return self.status_text or 'Sẵn sàng'
        if self.process is not None:
            return 'Đang tắt camera…' if self.process.asked else 'Đang bật camera và node docking…'
        if not self.nav2_on:
            return 'Nav2 chưa chạy. Bấm Bật Nav2 và RViz, camera và docking sẽ tự bật theo.'
        return 'Đang bật camera và node docking…' if self.wanted else 'Camera đang tắt. Bấm Bật camera để dùng.'

    def draw_camera(self, state):
        if state not in ('SEEN', 'LOST'):
            self.view.setText('Chưa có ảnh camera')
            return
        msg = self.link.take_image()
        if msg is None or msg.encoding not in IMAGE_FORMATS:
            return
        image = QImage(bytes(msg.data), msg.width, msg.height, msg.step, IMAGE_FORMATS[msg.encoding])
        picture = QPixmap.fromImage(image.scaled(self.view.size(), Qt.AspectRatioMode.KeepAspectRatio,
                                                 Qt.TransformationMode.SmoothTransformation))
        info = self.link.watcher.info
        if state == 'SEEN' and info:
            painter = QPainter(picture)
            painter.scale(picture.width() / info.width, picture.height() / info.height)     # góc tag theo ảnh lớn
            painter.setPen(QPen(QColor('#36d17c'), 5))
            for corners in self.link.watcher.corners:
                painter.drawPolygon(QPolygonF([QPointF(*point) for point in corners]))
            painter.end()
        self.view.setPixmap(picture)
