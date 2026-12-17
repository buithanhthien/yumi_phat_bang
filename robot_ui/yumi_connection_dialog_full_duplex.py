"""Persistent TCP client for the Yumi connection popup."""
from ipaddress import IPv4Address

from PyQt6.QtCore import QSettings, Qt, QTimer, pyqtSignal
from PyQt6.QtNetwork import QAbstractSocket, QHostAddress, QNetworkInterface, QTcpSocket
from PyQt6.QtWidgets import (
    QDialog, QFormLayout, QHBoxLayout, QLabel, QLineEdit, QPushButton, QVBoxLayout,
)

from styles import DIALOG_STYLESHEET


YUMI_ACTIONS = {
    'PHATBANG': 'Phát bằng',
    'THATIM': 'Thả tim',
    'NHAYMUA': 'Nhảy múa',
}


class YumiConnectionDialog(QDialog):
    job_started = pyqtSignal(str)
    job_done = pyqtSignal(str)
    job_error = pyqtSignal(str)
    connection_lost = pyqtSignal(str)

    def __init__(self, parent):
        super().__init__(parent)
        self.setWindowTitle('Giao tiếp với Yumi')
        self.setWindowFlag(Qt.WindowType.FramelessWindowHint, True)
        self.setStyleSheet(DIALOG_STYLESHEET)
        self.setMinimumWidth(520)

        self._settings = QSettings('Yumi', 'RobotUI', self)
        self._socket = QTcpSocket(self)
        self._rx_buffer = bytearray()
        self._busy = False
        self._active_job = None
        self._connect_timer = QTimer(self)
        self._connect_timer.setSingleShot(True)
        self._connect_timer.setInterval(5000)
        self._connect_timer.timeout.connect(self._connect_timeout)

        self._network_ip = QLabel()
        self._network_ip.setWordWrap(True)
        self._network_timer = QTimer(self)
        self._network_timer.setInterval(2000)
        self._network_timer.timeout.connect(self._refresh_network_ip)

        self._ip = QLineEdit(self._settings.value('yumi_tcp/ip', '192.168.125.1', type=str))
        self._port = QLineEdit(self._settings.value('yumi_tcp/port', '5000', type=str))
        self._port.setInputMethodHints(Qt.InputMethodHint.ImhDigitsOnly)
        self._status = QLabel('Chưa kết nối.')
        self._status.setTextFormat(Qt.TextFormat.PlainText)
        self._status.setWordWrap(True)
        self._connect_button = QPushButton('Kết nối')
        self._connect_button.setObjectName('primary-btn')
        self._connect_button.clicked.connect(self._connect)
        self._disconnect_button = QPushButton('Ngắt kết nối')
        self._disconnect_button.clicked.connect(self.disconnect)

        self._phatbang_button = QPushButton('Phát bằng')
        self._phatbang_button.setObjectName('primary-btn')
        self._phatbang_button.clicked.connect(lambda: self._send_job('PHATBANG', 'Phát bằng'))
        self._thatim_button = QPushButton('Thả tim')
        self._thatim_button.clicked.connect(lambda: self._send_job('THATIM', 'Thả tim'))
        self._nhaymua_button = QPushButton('Nhảy múa')
        self._nhaymua_button.clicked.connect(lambda: self._send_job('NHAYMUA', 'Nhảy múa'))
        self._ping_button = QPushButton('Ping')
        self._ping_button.clicked.connect(lambda: self._send('PING'))
        self._status_button = QPushButton('Trạng thái')
        self._status_button.clicked.connect(lambda: self._send('STATUS'))

        self._job_buttons = (self._phatbang_button, self._thatim_button, self._nhaymua_button)
        self._utility_buttons = (self._ping_button, self._status_button)

        close_button = QPushButton('Đóng')
        close_button.clicked.connect(self.close)
        for button in (self._connect_button, self._disconnect_button,
                       *self._job_buttons, *self._utility_buttons, close_button):
            button.setAutoDefault(False)

        layout = QVBoxLayout(self)
        layout.setContentsMargins(24, 20, 24, 20)
        layout.setSpacing(12)
        title = QLabel(self.windowTitle())
        title.setObjectName('title')
        layout.addWidget(title)
        layout.addWidget(self._network_ip)
        form = QFormLayout()
        form.addRow('&IP YuMi', self._ip)
        form.addRow('&Port', self._port)
        layout.addLayout(form)
        for group in ((self._connect_button, self._disconnect_button),
                      self._job_buttons,
                      self._utility_buttons):
            row = QHBoxLayout()
            for button in group:
                row.addWidget(button, 1)
            layout.addLayout(row)
        layout.addWidget(self._status)
        layout.addWidget(close_button, alignment=Qt.AlignmentFlag.AlignRight)

        self._socket.stateChanged.connect(self._update_controls)
        self._socket.connected.connect(self._connected)
        self._socket.disconnected.connect(self._disconnected)
        self._socket.errorOccurred.connect(self._socket_error)
        self._socket.readyRead.connect(self._read_input)
        self._update_controls(self._socket.state())

    def is_connected(self):
        return self._socket.state() == QAbstractSocket.SocketState.ConnectedState

    def is_busy(self):
        return self._busy

    def send_job(self, command, label=None):
        code = str(command or '').strip().upper()
        if code not in YUMI_ACTIONS:
            return False, f'Hành động YuMi không hợp lệ: {command}'
        if not self.is_connected():
            return False, 'Chưa kết nối TCP tới YuMi.'
        if self._busy:
            return False, 'YuMi đang bận thực hiện hành động khác.'
        display = label or YUMI_ACTIONS[code]
        if self._send_job(code, display):
            return True, ''
        return False, f'Không gửi được lệnh {display} ({code}) tới YuMi.'

    def showEvent(self, event):
        super().showEvent(event)
        self._refresh_network_ip()
        self._network_timer.start()

    def hideEvent(self, event):
        self._network_timer.stop()
        super().hideEvent(event)

    def _refresh_network_ip(self):
        active = QNetworkInterface.InterfaceFlag.IsUp | QNetworkInterface.InterfaceFlag.IsRunning
        eth_interfaces = [
            interface for interface in QNetworkInterface.allInterfaces()
            if interface.type() == QNetworkInterface.InterfaceType.Ethernet
            and (interface.flags() & active) == active
        ]
        addresses = {
            entry.ip().toString()
            for interface in eth_interfaces
            for entry in interface.addressEntries()
            if entry.ip().protocol() == QAbstractSocket.NetworkLayerProtocol.IPv4Protocol
        }
        if addresses:
            value = ', '.join(sorted(addresses))
        elif eth_interfaces:
            value = 'Ethernet chưa có IPv4'
        else:
            value = 'Chưa kết nối dây Ethernet'
        self._network_ip.setText(f'IPv4 Ethernet của mini PC: {value}')

    def _update_controls(self, state):
        connected = state == QAbstractSocket.SocketState.ConnectedState
        disconnected = state == QAbstractSocket.SocketState.UnconnectedState
        if not connected:
            self._busy = False
            self._active_job = None
        can_send = connected and not self._busy
        self._ip.setEnabled(disconnected)
        self._port.setEnabled(disconnected)
        self._connect_button.setEnabled(disconnected)
        self._disconnect_button.setEnabled(not disconnected)
        for button in (*self._job_buttons, *self._utility_buttons):
            button.setEnabled(can_send)

    def _connect(self):
        if self._socket.state() != QAbstractSocket.SocketState.UnconnectedState:
            return
        try:
            address = IPv4Address(self._ip.text().strip())
        except ValueError:
            self._status.setText('Hãy nhập địa chỉ IPv4 hợp lệ.')
            return
        port = self._port.text().strip()
        if not (len(port) <= 5 and port.isascii() and port.isdecimal() and 1 <= int(port) <= 65535):
            self._status.setText('Port phải là số từ 1 đến 65535.')
            return

        port_number = int(port)
        self._ip.setText(str(address))
        self._port.setText(str(port_number))
        self._status.setText(f'Đang kết nối tới {address}:{port_number}…')
        self._connect_timer.start()
        self._socket.connectToHost(QHostAddress(str(address)), port_number)

    def _connected(self):
        self._connect_timer.stop()
        self._rx_buffer.clear()
        self._busy = False
        self._active_job = None
        self._socket.setSocketOption(QAbstractSocket.SocketOption.KeepAliveOption, 1)
        self._settings.setValue('yumi_tcp/ip', self._ip.text())
        self._settings.setValue('yumi_tcp/port', self._port.text())
        self._settings.sync()
        self._status.setText('Đã kết nối thành công tới YuMi.')
        self._update_controls(self._socket.state())

    def _disconnected(self):
        self._connect_timer.stop()
        self._rx_buffer.clear()
        self._busy = False
        self._active_job = None
        self._update_controls(self._socket.state())
        self.connection_lost.emit('Kết nối TCP tới YuMi đã bị ngắt.')

    def _connect_timeout(self):
        self._socket.abort()
        self._busy = False
        self._active_job = None
        self._status.setText('Kết nối thất bại. Đã hết thời gian chờ.')
        self._update_controls(self._socket.state())

    def _socket_error(self, _error):
        was_connecting = self._connect_timer.isActive()
        message = 'Kết nối thất bại' if was_connecting else 'Mất kết nối'
        self._connect_timer.stop()
        self._busy = False
        self._active_job = None
        detail = f'{message}. {self._socket.errorString()}'
        self._status.setText(detail)
        self._update_controls(self._socket.state())
        if not was_connecting:
            self.connection_lost.emit(detail)

    def _read_input(self):
        # TCP is a byte stream; buffer until a complete newline-delimited message arrives.
        self._rx_buffer.extend(bytes(self._socket.readAll()))
        while b'\n' in self._rx_buffer:
            raw_message, _, remainder = self._rx_buffer.partition(b'\n')
            self._rx_buffer = bytearray(remainder)
            raw_message = raw_message.rstrip(b'\r')
            message = raw_message.decode('utf-8', errors='replace')
            if message.startswith('START:'):
                self._busy = True
                job = message.split(':', 1)[1].strip()
                self._active_job = job
                self._status.setText(f'YuMi đang thực hiện: {job}')
                self._update_controls(self._socket.state())
                self.job_started.emit(job)
            elif message.startswith('DONE:'):
                self._busy = False
                job = message.split(':', 1)[1].strip()
                self._active_job = None
                self._status.setText(f'YuMi đã hoàn thành: {job}')
                self._update_controls(self._socket.state())
                self.job_done.emit(job)
            elif message.startswith('ERR:'):
                self._busy = False
                self._active_job = None
                self._status.setText(f'YuMi báo lỗi: {message}')
                self._update_controls(self._socket.state())
                self.job_error.emit(message)
            else:
                self._status.setText(f'Nhận từ YuMi: {message}')
            print(f'[TCP RX] {message}', flush=True)

    def disconnect(self):
        self._connect_timer.stop()
        self._rx_buffer.clear()
        self._busy = False
        if self._socket.state() == QAbstractSocket.SocketState.ConnectedState:
            self._socket.disconnectFromHost()
        else:
            self._socket.abort()
        self._status.setText('Đã yêu cầu ngắt kết nối.')
        self._update_controls(self._socket.state())

    def _send_job(self, command, label):
        if self._socket.state() != QAbstractSocket.SocketState.ConnectedState or self._busy:
            return False
        self._busy = True
        self._active_job = command
        self._update_controls(self._socket.state())
        if self._send(command):
            self._status.setText(f'Đã gửi lệnh {label} ({command}), chờ YuMi thực hiện…')
            return True
        self._busy = False
        self._active_job = None
        self._update_controls(self._socket.state())
        self.job_error.emit(f'Không gửi được lệnh {command} tới YuMi.')
        return False

    def _send(self, command):
        if self._socket.state() != QAbstractSocket.SocketState.ConnectedState:
            return False
        payload = command.encode('utf-8') if isinstance(command, str) else bytes(command)
        if not payload.endswith(b'\n'):
            payload += b'\n'
        if self._socket.write(payload) == len(payload):
            display = payload.rstrip(b'\r\n').decode('utf-8', errors='replace')
            self._status.setText(f'Đã gửi: {display}')
            return True
        self._socket.abort()
        self._busy = False
        self._update_controls(self._socket.state())
        self._status.setText('Không gửi được dữ liệu. Đã ngắt kết nối.')
        return False
