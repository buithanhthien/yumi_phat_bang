"""Phan dung chung cho cua so docking va cot Docking cua robot_ui. Khong can ROS dang chay."""
import subprocess
import sys
from types import SimpleNamespace as Obj

import pytest

from yumi_apriltag_real import dock_states, goal_tolerance, predock_store, settings, tag_watch, teleop_control


class Clock:
    now = 100.0

    def __call__(self):
        return self.now


# ---------- trang thai ----------
def test_status_becomes_text_and_led():
    status = {'state': 'REVERSE', 'attempt': 2, 'max_attempts': 10, 'text': 'thấy tag', 'reason': 'mất tag'}
    shown, line = dock_states.describe(status)
    assert shown == 'Lần 2/10. Đang lùi vào dock\nthấy tag\nLần trước hỏng vì: mất tag'
    assert line == 'Lần 2/10. Đang lùi vào dock: thấy tag'
    idle = {'state': 'IDLE', 'attempt': 0, 'max_attempts': 10, 'text': '', 'reason': ''}
    assert dock_states.describe(idle) == ('Sẵn sàng', '')
    assert [dock_states.lit_led(s) for s in ('DOCKED', 'FAILED', 'REVERSE')] == ['DOCKED', 'FAILED', 'WAIT']
    assert set(dock_states.RESTING) <= set(dock_states.STATES)


# ---------- theo doi tag ----------
class Buffer:
    """TF gia: tag tren tuong y = 2 m, xe quay duoi vao tuong."""
    stamp = 0

    def __init__(self, gap):
        self.gap = gap

    def lookup_transform(self, fixed, frame, _):
        s = 0.5 ** 0.5
        place, turn = {'dock_tag': ((0.0, 2.0, 0.145), (s, 0.0, 0.0, s)),
                       'base_link': ((0.0, 2.0 - self.gap - 0.5, 0.0), (0.0, 0.0, -s, s))}[frame]
        return Obj(transform=Obj(translation=Obj(**dict(zip('xyz', place))),
                                 rotation=Obj(**dict(zip('xyzw', turn)))), header=Obj(stamp=self.stamp))


def test_tag_seen_lost_and_silent_camera(monkeypatch):
    clock = Clock()
    monkeypatch.setattr(tag_watch.time, 'monotonic', clock)
    buffer = Buffer(gap=1.0)
    watch = tag_watch.TagWatch(buffer, tail=0.5, tag_half=(0.07, 0.025))
    assert watch.look().state == 'WAIT'
    empty, one = Obj(detections=[]), Obj(detections=[Obj(corners=[Obj(x=0, y=0)] * 4)])
    watch.on_detections(one)
    sight = watch.look()
    assert sight.state == 'SEEN' and sight.pose == pytest.approx((1.0, 0.0, 0.0), abs=1e-6)
    assert sight.news.startswith('THẤY TAG  cách tường 1.00 m') and watch.look().news == ''
    watch.on_detections(empty)
    assert watch.look().state == 'SEEN'                 # mot khung hinh trong chua phai la mat tag
    for _ in range(tag_watch.LOST_FRAMES):
        watch.on_detections(empty)
    buffer.gap = 0.6                                    # xe van chay: tinh theo tag da nho trong odom
    sight = watch.look()
    assert sight.state == 'LOST' and sight.news.startswith('MẤT TAG')
    assert sight.pose[0] == pytest.approx(0.6)
    clock.now += tag_watch.STALE + 0.1
    assert watch.look().state == 'STALE'


# ---------- lai tay ----------
def test_keys_ramp_up_stop_and_go_silent(monkeypatch):
    clock, sent = Clock(), []
    monkeypatch.setattr(teleop_control, 'monotonic', clock)
    keys = teleop_control.KeyDrive(teleop_control.TeleopControl(), lambda v, w: sent.append((v, w)))

    def ticks(n):
        for _ in range(n):
            clock.now += 0.05
            keys.tick()
    ticks(3)
    assert sent == []                                   # chua bam gi thi khong gui, de Nav2 lai xe
    keys.press('W')
    ticks(20)
    assert sent[0][0] < 0.05 and sent[-1] == (0.15, 0.0)
    keys.release('W')
    ticks(40)
    stop = sent.index((0.0, 0.0))
    assert sent[stop:] == [(0.0, 0.0)] * 4 and not keys.driving
    keys.press('A')
    ticks(5)
    clock.now += 1.0                                    # giao dien treo 1 s: khong duoc chay tiep lenh cu
    keys.tick()
    assert sent[-1] == (0.0, 0.0) and not keys.driving
    sent.clear()
    keys.press('S')
    ticks(5)
    keys.halt()
    ticks(10)
    assert sent[-4:] == [(0.0, 0.0)] * 4 and len(sent) == 9


# ---------- pre-dock ----------
def test_predock_keeps_its_map(tmp_path):
    path = tmp_path / 'predock.yaml'
    poses = {'P1': {'x': -0.6, 'y': 0.63, 'yaw': -1.57}, 'P2': {'x': 1.0, 'y': 0.5, 'yaw': 0.2, 'map': 'X5'}}
    predock_store.save(path, poses)
    assert predock_store.load(path) == poses


# ---------- nhan ra chuong trinh dang chay ----------
def test_running_program_is_found_in_its_own_domain(tmp_path, monkeypatch):
    program = tmp_path / 'fake_dock_node'
    program.write_text('import time; print("chay", flush=True); time.sleep(30)')
    process = subprocess.Popen([sys.executable, str(program)], env={'ROS_DOMAIN_ID': '77'},
                               stdout=subprocess.PIPE)
    try:
        process.stdout.readline()
        monkeypatch.setenv('ROS_DOMAIN_ID', '77')
        assert settings.running('/fake_dock_node') and not settings.running('/other_node')
        monkeypatch.setenv('ROS_DOMAIN_ID', '78')
        assert not settings.running('/fake_dock_node')
    finally:
        process.kill()
        process.wait()


# ---------- sai so toi dich cua Nav2 ----------
class Nav2:
    """controller_server gia."""

    def __init__(self, values, ready=True):
        self.values, self.ready, self.writes = values, ready, []

    def services_are_ready(self):
        return self.ready

    def get_parameters(self, _):
        return self.future(Obj(values=[Obj(double_value=v) for v in self.values]))

    def set_parameters(self, parameters):
        self.values = [p.value for p in parameters]
        self.writes.append(self.values)
        return self.future(None)

    def future(self, answer):
        return Obj(add_done_callback=lambda call: call(Obj(result=lambda: answer)))


@pytest.fixture
def tolerance(monkeypatch):
    def make(nav2):
        monkeypatch.setattr(goal_tolerance, 'AsyncParameterClient', lambda *_: nav2)
        node = Obj(get_logger=lambda: Obj(warn=lambda text: None))
        return goal_tolerance.GoalTolerance(node, (0.10, 0.10))
    return make


def test_nav2_tolerance_is_tightened_then_given_back(tolerance):
    nav2 = Nav2([0.25, 0.25])
    goal = tolerance(nav2)
    assert goal.tighten(0.0) and nav2.values == [0.10, 0.10]
    goal.restore()
    goal.restore()
    assert nav2.writes == [[0.10, 0.10], [0.25, 0.25]]


def test_nav2_that_is_already_strict_is_left_alone(tolerance):
    nav2 = Nav2([0.05, 0.10])
    goal = tolerance(nav2)
    assert goal.tighten(0.0)
    goal.restore()
    assert nav2.writes == []


def test_silent_nav2_does_not_block_docking(tolerance):
    goal = tolerance(Nav2([0.25, 0.25], ready=False))
    assert not goal.tighten(0.0) and not goal.tighten(1.0)
    assert goal.tighten(goal_tolerance.PATIENCE + 0.1)
