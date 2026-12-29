"""Siet sai so toi dich cua Nav2 trong luc docking, xong thi tra lai so cu.

Nav2 cua robot_ui coi la da toi khi con cach dich 0,25 m va lech 14 do: du de di lai, chua du de camera
thay tag. Doi ngay tren controller_server dang chay, khong dung vao file tham so nao cua robot.
"""
from rclpy.parameter import Parameter
from rclpy.parameter_client import AsyncParameterClient

NAMES = ['goal_checker.xy_goal_tolerance', 'goal_checker.yaw_goal_tolerance']
PATIENCE = 2.0          # s: cho Nav2 tra loi, qua thi chay voi sai so san co


class GoalTolerance:
    def __init__(self, node, wanted):
        self.node, self.wanted = node, list(wanted)
        self.client = AsyncParameterClient(node, '/controller_server')
        self.before = None              # so cua Nav2 truoc khi siet, None = khong co gi phai tra lai
        self.clear()

    def clear(self):
        self.since, self.sent, self.done = None, False, False

    def tighten(self, now):
        """Goi moi nhip truoc khi gui dich. True khi Nav2 da nhan so moi, hoac da cho qua lau."""
        if self.since is None:
            self.since = now
        if not self.sent and self.client.services_are_ready():
            self.sent = True
            self.client.get_parameters(NAMES).add_done_callback(self.on_values)
        if not self.done and now - self.since > PATIENCE:
            self.done = True
            self.node.get_logger().warn('Nav2 không cho siết sai số tới đích, xe có thể dừng còn lệch pre-dock')
        return self.done

    def on_values(self, future):
        if not self.sent or self.done:  # da huy docking, hoac da thoi cho
            return
        now = [value.double_value for value in future.result().values]
        if len(now) != 2 or min(now) <= 0.0 or all(a <= b for a, b in zip(now, self.wanted)):
            self.done = True            # Nav2 da du chat, hoac khong co hai so nay
            return
        self.before = now
        self.write(self.wanted).add_done_callback(lambda _: setattr(self, 'done', True))

    def restore(self):
        if self.before:
            self.write(self.before)
            self.before = None
        self.clear()

    def write(self, values):
        return self.client.set_parameters([Parameter(n, value=v) for n, v in zip(NAMES, values)])
