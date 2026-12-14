"""Persistent TCP client for the Yumi connection popup."""
from ipaddress import IPv4Address

from PyQt6.QtCore import QSettings, Qt, QTimer
from PyQt6.QtNetwork import QAbstractSocket, QHostAddress, QNetworkInterface, QTcpSocket
from PyQt6.QtWidgets import (
    QDialog, QFormLayout, QHBoxLayout, QLabel, QLineEdit, QPushButton, QVBoxLayout,
)

from styles import DIALOG_STYLESHEET


class YumiConnectionDialog(QDialog):
    def __init__(self, parent):
        super().__init__(parent)
        self.setWindowTitle('Giao tiếp với Yumi')
        self.setWindowFlag(Qt.WindowType.FramelessWindowHint, True)
        self.setStyleSheet(DIALOG_STYLESHEET)
        self.setMinimumWidth(440)

        self._settings = QSettings('Yumi', 'RobotUI', self)
        self._socket = QTcpSocket(self)
        self._rx_buffer = bytearray()
        self._connect_timer = QTimer(self)
        self._connect_timer.setSingleShot(True)
        self._connect_timer.setInterval(5000)
        self._connect_timer.timeout.connect(self._connect_timeout)

        self._wifi_ip = QLabel()
        self._wifi_ip.setWordWrap(True)
        self._wifi_timer = QTimer(self)
        self._wifi_timer.setInterval(2000)
        self._wifi_timer.timeout.connect(self._refresh_wifi_ip)

        self._ip = QLineEdit(self._settings.value('yumi_tcp/ip', '192.168.125.11', type=str))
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
        self._run_button = QPushButton('Chạy robot')
        self._run_button.clicked.connect(lambda: self._send(b'RUN'))
        self._stop_button = QPushButton('Dừng')
        self._stop_button.setObjectName('danger-btn')
        self._stop_button.clicked.connect(lambda: self._send(b'STOP'))
        close_button = QPushButton('Đóng')
        close_button.clicked.connect(self.close)
        for button in (self._connect_button, self._disconnect_button, self._run_button,
                       self._stop_button, close_button):
            button.setAutoDefault(False)

        layout = QVBoxLayout(self)
        layout.setContentsMargins(24, 20, 24, 20)
        layout.setSpacing(12)
        title = QLabel(self.windowTitle())
        title.setObjectName('title')
        layout.addWidget(title)
        layout.addWidget(self._wifi_ip)
        form = QFormLayout()
        form.addRow('&IP laptop', self._ip)
        form.addRow('&Port', self._port)
        layout.addLayout(form)
        for pair in ((self._connect_button, self._disconnect_button),
                     (self._run_button, self._stop_button)):
            row = QHBoxLayout()
            for button in pair:
                row.addWidget(button, 1)
            layout.addLayout(row)
        layout.addWidget(self._status)
        layout.addWidget(close_button, alignment=Qt.AlignmentFlag.AlignRight)

        self._socket.stateChanged.connect(self._update_controls)
        self._socket.connected.connect(self._connected)
        self._socket.errorOccurred.connect(self._socket_error)
        self._socket.readyRead.connect(self._read_input)
        self._update_controls(self._socket.state())

    def showEvent(self, event):
        super().showEvent(event)
        self._refresh_wifi_ip()
        self._wifi_timer.start()

    def hideEvent(self, event):
        self._wifi_timer.stop()
        super().hideEvent(event)

    def _refresh_wifi_ip(self):
        active = QNetworkInterface.InterfaceFlag.IsUp | QNetworkInterface.InterfaceFlag.IsRunning
        wifi_interfaces = [
            interface for interface in QNetworkInterface.allInterfaces()
            if interface.type() == QNetworkInterface.InterfaceType.Wifi
            and (interface.flags() & active) == active
        ]
        addresses = {
            entry.ip().toString()
            for interface in wifi_interfaces
            for entry in interface.addressEntries()
            if entry.ip().protocol() == QAbstractSocket.NetworkLayerProtocol.IPv4Protocol
        }
        if addresses:
            value = ', '.join(sorted(addresses))
        elif wifi_interfaces:
            value = 'Wi-Fi chưa có IPv4'
        else:
            value = 'Chưa kết nối Wi-Fi'
        self._wifi_ip.setText(f'IPv4 Wi-Fi của mini PC: {value}')

    def _update_controls(self, state):
        connected = state == QAbstractSocket.SocketState.ConnectedState
        disconnected = state == QAbstractSocket.SocketState.UnconnectedState
        self._ip.setEnabled(disconnected)
        self._port.setEnabled(disconnected)
        self._connect_button.setEnabled(disconnected)
        self._disconnect_button.setEnabled(not disconnected)
        self._run_button.setEnabled(connected)
        self._stop_button.setEnabled(connected)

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
        self._socket.setSocketOption(QAbstractSocket.SocketOption.KeepAliveOption, 1)
        self._settings.setValue('yumi_tcp/ip', self._ip.text())
        self._settings.setValue('yumi_tcp/port', self._port.text())
        self._settings.sync()
        self._status.setText('Đã kết nối thành công.')

    def _connect_timeout(self):
        self._socket.abort()
        self._status.setText('Kết nối thất bại. Đã hết thời gian chờ.')

    def _socket_error(self, _error):
        message = 'Kết nối thất bại' if self._connect_timer.isActive() else 'Mất kết nối'
        self._connect_timer.stop()
        self._status.setText(f'{message}. {self._socket.errorString()}')

    def _read_input(self):
        # TCP is a byte stream; buffer until a complete newline-delimited message arrives.
        self._rx_buffer.extend(bytes(self._socket.readAll()))
        while b'\n' in self._rx_buffer:
            raw_message, _, remainder = self._rx_buffer.partition(b'\n')
            self._rx_buffer = bytearray(remainder)
            raw_message = raw_message.rstrip(b'\r')
            message = raw_message.decode('utf-8', errors='replace')
            self._status.setText(f'Nhận từ laptop: {message}')
            print(f'[TCP RX] {message}', flush=True)

    def disconnect(self):
        self._connect_timer.stop()
        self._rx_buffer.clear()
        if self._socket.state() == QAbstractSocket.SocketState.ConnectedState:
            self._socket.disconnectFromHost()
        else:
            self._socket.abort()
        self._status.setText('Đã yêu cầu ngắt kết nối.')

    def _send(self, command):
        if self._socket.state() != QAbstractSocket.SocketState.ConnectedState:
            return
        payload = command.encode('utf-8') if isinstance(command, str) else bytes(command)
        if not payload.endswith(b'\n'):
            payload += b'\n'
        if self._socket.write(payload) == len(payload):
            display = payload.rstrip(b'\r\n').decode('utf-8', errors='replace')
            self._status.setText(f'Đã gửi: {display}')
        else:
            self._socket.abort()
            self._status.setText('Không gửi được dữ liệu. Đã ngắt kết nối.')
