"""Manual control: keyboard mixing and acceleration limits, independent of Qt/ROS.

TeleopControl chep nguyen tu zackon_docking/src/dock_shape_sim (control/teleop.py).
KeyDrive them viec gui lenh deu dan, dung chung cho cua so docking va robot_ui.
"""

from dataclasses import dataclass, field
from math import isfinite
from time import monotonic


def approach(current, target, maximum_change):
    return current + max(-maximum_change, min(maximum_change, target - current))


@dataclass
class TeleopControl:
    max_linear: float = 0.15
    max_angular: float = 0.50
    linear_acceleration: float = 0.30
    angular_acceleration: float = 1.00
    keys: set = field(default_factory=set)
    linear: float = 0.0
    angular: float = 0.0

    @property
    def target(self):
        return ((int('W' in self.keys) - int('S' in self.keys)) * self.max_linear,
                (int('A' in self.keys) - int('D' in self.keys)) * self.max_angular)

    def step(self, dt):
        # Never continue an old input after the UI event loop stalls.
        if not isfinite(dt) or dt < 0.0 or dt > 0.25:
            self.stop()
            return self.linear, self.angular
        target_linear, target_angular = self.target
        self.linear = approach(
            self.linear, target_linear, self.linear_acceleration * dt)
        self.angular = approach(
            self.angular, target_angular, self.angular_acceleration * dt)
        return self.linear, self.angular

    def stop(self):
        self.keys.clear()
        self.linear = self.angular = 0.0


class KeyDrive:
    """Giu phim de chay, nha phim thi giam toc roi dung. Dung xong gui them 3 lenh 0 roi im lang.

    send(v, w) gui lenh that. tick() phai duoc goi deu (20 Hz) tu chinh vong lap nhan phim: vong lap do
    ma treo thi khong con lenh nao gui di, velocity_arbiter tu cho xe dung.
    """

    def __init__(self, control, send):
        self.control, self.send = control, send
        self.driving, self.zeros, self.last = False, 0, monotonic()

    def press(self, key):
        if not self.driving:
            self.last = monotonic()
        self.driving = True
        self.control.keys.add(key)

    def release(self, key):
        self.control.keys.discard(key)

    def halt(self):
        self.control.stop()
        self.driving, self.zeros = False, 3
        self.send(0.0, 0.0)

    def tick(self):
        now = monotonic()
        dt, self.last = now - self.last, now
        if self.driving:
            self.send(*self.control.step(dt))
            if not (self.control.keys or self.control.linear or self.control.angular):
                self.driving, self.zeros = False, 3
        elif self.zeros:
            self.send(0.0, 0.0)
            self.zeros -= 1
