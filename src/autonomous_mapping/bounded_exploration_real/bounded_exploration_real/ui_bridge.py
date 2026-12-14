"""Asynchronous, idempotent startup and popup commands for a mapping mission."""
import json
import math
import time
import uuid
from pathlib import Path

import rclpy
from frontier_exploration_ros2.srv import StartMission
from lifecycle_msgs.srv import GetState
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import Bool, String
from std_srvs.srv import Trigger


class MissionBridge(Node):
    NAV_NODES = ('controller_server', 'planner_server', 'behavior_server',
                 'velocity_smoother', 'collision_monitor', 'bt_navigator')
    LIVE_PHASES = ('arming', 'exploring', 'observing', 'paused', 'stopping', 'returning', 'saving')

    def __init__(self):
        super().__init__('bounded_mapping_ui_bridge')
        self.directory = Path(self.declare_parameter('session_dir', '').value)
        self.startup_timeout = float(self.declare_parameter('startup_timeout', 90.).value)
        self.service_timeout = float(self.declare_parameter('service_timeout', 10.).value)
        self.max_attempts = int(self.declare_parameter('start_attempts', 3).value)
        if not all(math.isfinite(v) and v > 0 for v in (self.startup_timeout, self.service_timeout)):
            raise ValueError('Invalid bridge timeouts')
        if self.max_attempts < 1:
            raise ValueError('Invalid start attempts')
        self.mission_clients = {
            action: self.create_client(Trigger, '/bounded_exploration/' + action)
            for action in ('get_status', 'pause', 'resume', 'finish', 'cancel')}
        self.start_client = self.create_client(StartMission, '/bounded_exploration/start_session')
        self.lifecycle_clients = {
            name: self.create_client(GetState, '/' + name + '/get_state') for name in self.NAV_NODES}
        self.lifecycle_pending = {}
        self.lifecycle_active = {}
        self.request_id = uuid.uuid4().hex
        self.phase, self.detail, self.sequence = 'idle', '', 0
        self.pending = None
        self.pending_action = None
        self.pending_at = 0.
        self.started = False
        self.failed = False
        self.stopped = False
        self.attempts = 0
        self.snapshot = None
        self.snapshot_at = 0.
        self.verify_after = None
        self.next_probe_at = 0.
        self.next_attempt_at = 0.
        self.born = time.monotonic()
        self.last_notice = None
        self.estop = self.create_publisher(Bool, '/velocity_arbiter/emergency_stop', 1)
        self.create_subscription(
            String, '/bounded_exploration/status', self.status,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.create_timer(.2, self.tick)
        self.notice('WAIT_SERVICES', f'request_id={self.request_id}')

    def notice(self, step, detail=''):
        value = (step, detail)
        if value != self.last_notice:
            self.get_logger().info(f'{step} request_id={self.request_id} {detail}')
            self.last_notice = value

    def status(self, message):
        try:
            self.observe(json.loads(message.data), queried=False)
        except (ValueError, KeyError, TypeError) as exc:
            self.get_logger().warning(f'Invalid mission status: {exc}')

    def observe(self, value, queried):
        if not isinstance(value, dict) or not isinstance(value.get('state'), str):
            raise ValueError('Missing mission state')
        if self.failed:
            return
        state = value['state']
        if value.get('start_request_id') == self.request_id and value.get('mission_id'):
            newly_confirmed = not self.started
            self.started = True
            self.verify_after = None
            if self.pending_action == 'start':
                self.drop_pending()
            if newly_confirmed:
                self.notice('START_CONFIRMED', f"mission_id={value['mission_id']} state={state}")
        if self.started:
            if state != self.phase or value.get('detail', '') != self.detail:
                self.notice('MISSION_' + state.upper(), value.get('detail', ''))
            self.phase, self.detail = state, value.get('detail', '')
        if queried:
            self.snapshot, self.snapshot_at = value, time.monotonic()

    def drop_pending(self):
        if self.pending is not None:
            client = self.start_client if self.pending_action == 'start' else self.mission_clients[self.pending_action]
            client.remove_pending_request(self.pending)
        self.pending = None
        self.pending_action = None

    def call(self, action):
        client = self.start_client if action == 'start' else self.mission_clients[action]
        if not client.service_is_ready():
            return False
        request = StartMission.Request(request_id=self.request_id) if action == 'start' else Trigger.Request()
        self.pending = client.call_async(request)
        self.pending_action = action
        self.pending_at = time.monotonic()
        if action == 'start':
            self.attempts += 1
        self.get_logger().info(
            f'REQUEST action={action} request_id={self.request_id} attempt={self.attempts}')
        return True

    def fault(self, reason, stop_required=True):
        if self.failed:
            return
        self.failed = True
        self.phase, self.detail = 'failed', reason
        self.drop_pending()
        if stop_required:
            self.estop.publish(Bool(data=True))
        self.get_logger().error(
            f'BRIDGE_FAILED request_id={self.request_id} elapsed={time.monotonic()-self.born:.1f}s '
            f'estop={stop_required} reason={reason}')

    def finish_pending(self, now):
        if self.pending is None:
            return
        action = self.pending_action
        if not self.pending.done():
            if now - self.pending_at <= self.service_timeout:
                return
            self.drop_pending()
            self.get_logger().warning(
                f'RESPONSE_TIMEOUT action={action} request_id={self.request_id}')
            if action == 'start':
                self.verify_after = now
                self.next_probe_at = 0.
                self.notice('VERIFY_START', 'Đối chiếu get_status trước khi thử lại')
            elif self.started or action != 'get_status':
                self.fault(f'Không xác nhận được phản hồi {action}')
            return
        future = self.pending
        self.pending = self.pending_action = None
        try:
            response = future.result()
            if action == 'get_status':
                if not response.success:
                    raise ValueError(response.message)
                self.observe(json.loads(response.message), queried=True)
            elif action == 'start':
                self.get_logger().info(
                    f'START_RESPONSE request_id={self.request_id} accepted={response.accepted} '
                    f'mission_id={response.mission_id} state={response.state} message={response.message}')
                if response.accepted and response.mission_id:
                    self.started = True
                    self.verify_after = None
                    self.phase = response.state
                    self.detail = response.message
                else:
                    self.next_attempt_at = now + 1.
                    self.notice('WAIT_READY', response.message)
            else:
                self.get_logger().info(
                    f'COMMAND_RESPONSE action={action} success={response.success} message={response.message}')
                if not response.success:
                    self.detail = response.message
        except Exception as exc:
            self.get_logger().warning(f'RESPONSE_ERROR action={action}: {exc}')
            if action == 'start':
                self.verify_after = now
                self.next_probe_at = 0.
            elif self.started or action != 'get_status':
                self.fault(f'Lỗi phản hồi {action}: {exc}')

    def check_lifecycle(self, now):
        for name, client in self.lifecycle_clients.items():
            pending = self.lifecycle_pending.get(name)
            if pending is not None:
                future, sent_at = pending
                if future.done():
                    try:
                        self.lifecycle_active[name] = (future.result().current_state.id == 3, now)
                    except Exception:
                        self.lifecycle_active[name] = (False, now)
                    del self.lifecycle_pending[name]
                elif now - sent_at > self.service_timeout:
                    client.remove_pending_request(future)
                    del self.lifecycle_pending[name]
                    self.lifecycle_active[name] = (False, now)
                continue
            _, checked_at = self.lifecycle_active.get(name, (False, 0.))
            if now - checked_at >= 1. and client.service_is_ready():
                self.lifecycle_pending[name] = (client.call_async(GetState.Request()), now)
        return [name for name in self.NAV_NODES if not (
            self.lifecycle_active.get(name, (False, 0.))[0]
            and now - self.lifecycle_active[name][1] < 2.5)]

    def advance_start(self, now):
        if now - self.born > self.startup_timeout:
            self.fault('Hết thời gian chờ khởi động: ' + self.detail, stop_required=self.attempts > 0)
            return
        waiting = self.check_lifecycle(now)
        if self.pending is not None:
            return
        if now >= self.next_probe_at:
            if self.call('get_status'):
                self.next_probe_at = now + 1.
                return
        if self.snapshot is None or now - self.snapshot_at > 2.5:
            self.detail = 'Chờ service trạng thái mission'
            self.notice('WAIT_SERVICES', self.detail)
            return
        if self.verify_after is not None:
            if self.snapshot_at <= self.verify_after:
                return
            if self.snapshot['state'] != 'idle':
                self.fault('Start chưa xác nhận và trạng thái mission không phải idle')
                return
            self.verify_after = None
        if self.snapshot['state'] in self.LIVE_PHASES:
            self.fault('Mission đang chạy với request_id khác', stop_required=False)
            return
        if waiting:
            self.detail = 'Chờ Nav2 active: ' + ', '.join(waiting)
            self.notice('WAIT_NAV2', self.detail)
            return
        if not self.snapshot.get('start_ready', False):
            self.detail = self.snapshot.get('start_wait_reason', 'Chờ map/TF/cảm biến')
            self.notice('WAIT_READY', self.detail)
            return
        if now < self.next_attempt_at:
            return
        if self.attempts >= self.max_attempts:
            self.fault('Đã hết số lần thử Start')
            return
        if not self.call('start'):
            self.detail = 'Chờ service start_session'
            self.notice('WAIT_SERVICES', self.detail)

    def tick(self):
        now = time.monotonic()
        pulse = self.directory / 'heartbeat'
        if not pulse.exists() or time.time() - pulse.stat().st_mtime > 1.5:
            self.fault('Mất heartbeat giao diện', stop_required=self.attempts > 0)
            if not self.stopped and self.mission_clients['cancel'].service_is_ready():
                self.mission_clients['cancel'].call_async(Trigger.Request())
                self.stopped = True
            return
        if not self.failed:
            self.finish_pending(now)
            if not self.started and not self.failed:
                self.advance_start(now)
            elif not self.failed and self.pending is None:
                path = self.directory / 'command'
                try:
                    if path.exists():
                        sequence, command = json.loads(path.read_text())
                        if sequence > self.sequence and command in ('pause', 'resume', 'finish'):
                            if self.call(command):
                                self.sequence = sequence
                except (ValueError, OSError, TypeError) as exc:
                    self.get_logger().warning(f'Invalid UI command: {exc}')
                if self.pending is None and now >= self.next_probe_at:
                    if self.call('get_status'):
                        self.next_probe_at = now + 1.
        state = {'ready_to_save': 'complete', 'partial': 'complete', 'completed': 'complete',
                 'failed': 'fault', 'return_failed': 'fault', 'cancelled': 'fault'}.get(self.phase, self.phase)
        temporary = self.directory / 'status.tmp'
        temporary.write_text(json.dumps([state, self.detail, self.sequence]))
        temporary.replace(self.directory / 'status')


def main():
    rclpy.init()
    node = MissionBridge()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
