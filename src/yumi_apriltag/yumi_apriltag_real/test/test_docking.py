"""Test phan khong can ROS: hinh hoc, loc tag, va lui kin vong bang xe mo phong don gian."""
from math import cos, pi, sin

import numpy as np
import pytest

from yumi_apriltag_real import predock_store
from yumi_apriltag_real.dock_geometry import (TagEstimator, before_wall, compose, dock_error, in_lane, off_body,
                                              relative, standoff, tag_bearing, tag_stays_visible, turned_back)
from yumi_apriltag_real.obstacle_wait import ObstacleWait
from yumi_apriltag_real.quintic import (PlanningError, plan_quintic, rotation_collision,
                                        swept_collision)
from yumi_apriltag_real.tracker import TrajectoryTracker, TurnPulses

TAG = {'x': -0.6, 'y': 2.133, 'yaw': -pi / 2}
CAMERA = {'x': -0.505, 'y': -0.0325, 'yaw': pi}
TAIL = 0.50


def base_at(gap, lateral, yaw):
    """Tu the xe khi duoi cach tuong gap, lech lateral, xoay yaw."""
    tail = compose(TAG, {'x': gap, 'y': lateral, 'yaw': yaw})
    return compose(tail, {'x': TAIL, 'y': 0.0, 'yaw': 0.0})


@pytest.mark.parametrize('gap,lateral,yaw', [(1.0, 0, 0), (0.7, 0.2, 0.3), (0.2, -0.05, -0.1)])
def test_dock_error_is_inverse_of_base_at(gap, lateral, yaw):
    assert dock_error(base_at(gap, lateral, yaw), TAG, TAIL) == pytest.approx((gap, lateral, yaw))


def test_standoff_faces_away_from_wall():
    goal = standoff(TAG, 0.20, TAIL)
    assert (goal['x'], goal['y']) == pytest.approx((-0.6, 1.433))
    assert dock_error(goal, TAG, TAIL) == pytest.approx((0.20, 0.0, 0.0))


def test_tag_straight_behind_is_in_view():
    bearing, distance = tag_bearing(base_at(1.0, 0, 0), TAG, CAMERA)
    assert abs(bearing) < 0.05 and distance == pytest.approx(0.995, abs=0.01)


def test_near_measurements_win_over_far_noisy_ones():
    rng, tag = np.random.default_rng(1), TagEstimator()
    for d in np.linspace(1.2, 0.25, 150):
        noise = 0.12 * d ** 2
        tag.add({'x': TAG['x'] + rng.normal(0, 0.004 * d), 'y': TAG['y'],
                 'yaw': TAG['yaw'] + rng.normal(0, noise)}, d)
    assert tag.pose['yaw'] == pytest.approx(TAG['yaw'], abs=0.01)
    assert tag.pose['x'] == pytest.approx(TAG['x'], abs=0.002)


def test_single_wrong_measurement_is_rejected():
    tag = TagEstimator()
    for _ in range(10):
        assert tag.add(TAG, 1.0)
    assert not tag.add({**TAG, 'x': TAG['x'] + 0.5}, 1.0)
    assert tag.pose['x'] == pytest.approx(TAG['x'])


def test_estimator_restarts_when_everything_disagrees():
    tag, other = TagEstimator(), {**TAG, 'x': TAG['x'] + 0.5}
    for _ in range(10):
        tag.add(TAG, 1.0)
    for _ in range(25):
        tag.add(other, 1.0)
    assert tag.pose['x'] == pytest.approx(other['x'])


@pytest.mark.parametrize('lateral,yaw', [(0, 0), (0.10, 0), (-0.10, 0), (0.08, 0.1), (-0.08, 0.1)])
def test_reverse_ends_inside_tolerance(lateral, yaw):
    """Lui 0,8 m bang planner + tracker that, xe chay dung lenh, co gioi han gia toc."""
    base, goal = base_at(1.0, lateral, yaw), standoff(TAG, 0.20, TAIL)
    path = plan_quintic(turned_back(base), turned_back(goal))
    assert tag_stays_visible(path, TAG, CAMERA, 0.56, 0.0625)
    tracker, dt, v, w = TrajectoryTracker(path), 0.05, 0.0, 0.0
    for _ in range(1200):
        if dock_error(base, TAG, TAIL)[0] <= 0.204:
            break
        u = tracker.command(turned_back(base), dt)
        v += np.clip(-u.speed - v, -0.15 * dt, 0.15 * dt)
        w += np.clip(u.omega - w, -0.6 * dt, 0.6 * dt)
        base = {'x': base['x'] + v * cos(base['yaw']) * dt,
                'y': base['y'] + v * sin(base['yaw']) * dt, 'yaw': base['yaw'] + w * dt}
    gap, side, turn = dock_error(base, TAG, TAIL)
    assert abs(gap - 0.20) < 0.015 and abs(side) < 0.015 and abs(turn) < 0.05


def test_large_offset_would_lose_the_tag():
    path = plan_quintic(turned_back(base_at(0.7, 0.45, 0)), turned_back(standoff(TAG, 0.20, TAIL)))
    assert not tag_stays_visible(path, TAG, CAMERA, 0.56, 0.0625)


def test_obstacle_on_the_path_is_found():
    path = plan_quintic(turned_back(base_at(1.0, 0, 0)), turned_back(standoff(TAG, 0.20, TAIL)))
    size = {'half_length': 0.515, 'half_width': 0.35, 'margin': 0.03}
    wall = np.column_stack((np.linspace(-2, 0, 200), np.full(200, 2.135)))
    assert not swept_collision(path, wall, **size)
    assert swept_collision(path, np.vstack((wall, [-0.4, 1.8])), **size)


def test_robot_does_not_take_itself_for_an_obstacle():
    """Diem do that tren mini PC (26/12): lidar thay chinh than xe, sau 8 cm trong khung."""
    body = np.array([(-0.181, 0.237), (-0.151, 0.250), (-0.077, 0.268), (0.099, -0.228)])
    size, here = {'half_length': 0.515, 'half_width': 0.35}, {'x': 0.0, 'y': 0.0, 'yaw': 0.0}
    assert rotation_collision(here, 0.05, body, **size)
    beside = np.array([(0.0, 0.33), (0.49, 0.0)])               # vat that cham canh xe thi van giu
    kept = off_body(np.vstack((body, beside)), 0.465, 0.30)
    assert kept == pytest.approx(beside)
    assert rotation_collision(here, 0.05, kept, **size) == pytest.approx((0.0, 0.33))


def test_start_too_close_is_refused():
    with pytest.raises(PlanningError):
        plan_quintic(turned_back(base_at(0.21, 0, 0)), turned_back(standoff(TAG, 0.20, TAIL)))


def test_saved_predocks_survive_a_restart(tmp_path):
    path = tmp_path / 'config' / 'predock.yaml'
    assert predock_store.load(path) == {}
    poses = {'P1': {'x': -0.6, 'y': 0.63, 'yaw': -1.57}, 'P3': {'x': 1.0, 'y': 0.5, 'yaw': 0.2}}
    predock_store.save(path, poses)
    assert predock_store.load(path) == poses
    assert predock_store.next_name(poses) == 'P4' and predock_store.next_name({}) == 'P1'
    predock_store.save(path, {})
    assert predock_store.load(path) == {}


@pytest.mark.parametrize('text', ['P1: {x: 1}', '- 1', 'P1: {x: .nan, y: 0, yaw: 0}', 'P1: ['])
def test_broken_predock_file_is_reported(tmp_path, text):
    path = tmp_path / 'predock.yaml'
    path.write_text(text)
    with pytest.raises(ValueError):
        predock_store.load(path)


def test_small_turns_become_pulses_with_the_same_average():
    """Mach STM32 nang moi lenh xoay nho len 0,25 rad/s: chi duoc gui 0 hoac 0,25 tro len."""
    for wanted in (0.03, -0.1, 0.2):
        pulses = TurnPulses()
        sent = np.array([pulses.shape(wanted, 0.05, 0.25) for _ in range(400)])
        assert set(np.abs(sent)) == {0.0, 0.25}
        assert sent.mean() == pytest.approx(wanted, abs=0.004)
    assert TurnPulses().shape(-0.28, 0.05, 0.25) == -0.28       # du lon thi gui nguyen
    assert TurnPulses().shape(0.0, 0.05, 0.25) == 0.0


def test_relative_undoes_compose():
    a, b = {'x': 1.0, 'y': -2.0, 'yaw': 2.0}, {'x': 0.3, 'y': 0.7, 'yaw': -2.5}
    assert compose(a, relative(a, b)) == pytest.approx(b)


def test_estimator_restarts_from_a_real_measurement():
    """Bo trung binh cu thi phai bat dau lai tu so vua do, khong duoc tra ve goc toa do."""
    tag, moved = TagEstimator(), {'x': 2.0, 'y': 1.0, 'yaw': 0.5}
    for _ in range(10):
        tag.add({'x': 1.0, 'y': 1.0, 'yaw': 0.5}, 0.8)
    for _ in range(11):
        tag.add(moved, 0.8)
    assert tag.pose == pytest.approx(moved) and not tag.ready


@pytest.mark.parametrize('blocked,verdict,when', [
    (lambda t: t < 15, 'GO', 20),                       # di khoi luc 15 s: dem du 5 s roi lui
    (lambda t: t < 15 or 18 < t < 21, 'GO', 26),        # buoc lai khi dang dem: dem lai tu dau
    (lambda t: t < 298, 'GO', 303),                     # het 5 phut khi dang dem: van dem cho xong
    (lambda t: True, 'GIVE_UP', 300),                   # khong di: 5 phut moi bo
])
def test_waits_until_the_way_has_stayed_clear(blocked, verdict, when):
    patience, t, said = ObstacleWait(0.0, 5.0, 300.0), 0.0, 'STAY'
    while said == 'STAY':
        t += 0.05
        said = patience.look(t, blocked(t))
    assert said == verdict and t == pytest.approx(when, abs=0.11)


def test_lane_is_the_strip_in_front_of_the_tag():
    """Vat trong dai nay thi lui kieu nao cung vuong; nam ngoai, vd. canh ban, thi lui thang la tranh duoc."""
    for distance, lateral, inside in ((0.1, 0.0, True), (0.9, 0.37, True), (0.5, -0.37, True), (0.5, 0.39, False)):
        spot = compose(TAG, {'x': distance, 'y': lateral, 'yaw': 0.0})
        assert in_lane((spot['x'], spot['y']), TAG, 0.38) is inside


@pytest.mark.parametrize('yaw', [0.0, 0.35])
def test_a_person_in_front_of_the_wall_is_not_the_wall(yaw):
    """Chua thay tag: sau xe chi co tuong, ke ca khi dung cheo, thi di tim. Co chan nguoi truoc tuong thi cho."""
    base = {'x': 0.0, 'y': 0.0, 'yaw': yaw}
    wall = np.column_stack((np.full(300, -1.5), np.linspace(-1.5, 1.5, 300)))
    leg = np.array([(p['x'], p['y']) for p in (compose(base, {'x': -0.9, 'y': y, 'yaw': 0.0}) for y in (0.2, 0.22, 0.24))])
    assert before_wall(base, wall, 0.515, 0.35) is None
    assert before_wall(base, np.vstack((wall, leg)), 0.515, 0.35) >= len(wall)
    assert before_wall(base, np.empty((0, 2)), 0.515, 0.35) is None
