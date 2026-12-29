"""File so do, ghep file tham so Nav2, va phep do tag trung binh."""
import re
import shutil
import socket
import subprocess
import time
from pathlib import Path

import numpy as np
import pytest
import yaml

from yumi_apriltag_real import measure, settings
from yumi_apriltag_real.tag_geometry import matrix

PACKAGE = Path(__file__).parents[1]
MEASURED = PACKAGE / 'config' / 'measured.yaml'
# So do mau: sua so trong measured.yaml cua robot thi cac phep thu nay khong hong theo.
SAMPLE = '''camera:
  x: -0.505
  y: -0.0175
  z: -0.039
  roll: 0.0
  pitch: 0.0
  yaw: 3.14159
tag:
  black_edge: 0.0494
  places:
    6: -0.0426
    7: 0.0426
  map_x:
  map_y:
  map_yaw:
robot:
  tail: 0.500
  half_length: 0.515
  half_width: 0.35
'''
DOCKING = yaml.safe_load((PACKAGE / 'config' / 'docking.yaml').read_text())['/**']['ros__parameters']


def changed(tmp_path, old, new):
    path = tmp_path / 'measured.yaml'
    assert old in SAMPLE
    path.write_text(SAMPLE.replace(old, new))
    return path


def filled(tmp_path):
    text = '  map_x: -0.6\n  map_y: 2.1\n  map_yaw: -1.57\n'
    return changed(tmp_path, '  map_x:\n  map_y:\n  map_yaw:\n', text)


def test_file_of_the_robot_is_complete():
    settings.load(MEASURED)


def test_tag_place_may_be_empty(tmp_path):
    measured = settings.load(changed(tmp_path, '', ''))
    assert not settings.on_map(measured)
    empty, full = (set(settings.dock_params(m)) for m in (measured, settings.load(filled(tmp_path))))
    assert full - empty == {'tag_map.x', 'tag_map.y', 'tag_map.yaw'} and empty < full


def test_every_dock_node_parameter_is_given(tmp_path):
    measured = settings.load(filled(tmp_path))
    assert settings.on_map(measured)
    given = {**DOCKING, **settings.dock_params(measured)}
    code = (PACKAGE / 'yumi_apriltag_real' / 'dock_node.py').read_text()
    used = set(re.findall(r"self\.p\('([\w.]+)'\)", code))
    assert len(used) > 20 and used <= set(given)
    assert not set(DOCKING) & set(settings.dock_params(measured))       # moi so chi o mot noi


@pytest.mark.parametrize('old, new, where', [
    ('z: -0.039', 'z:', 'camera.z'), ('half_width: 0.35', 'half_width: rong', 'robot.half_width'),
    ('map_x:', 'map_x: 1.0', 'tag.map_y'), ('6: -0.0426', '6:', 'places.6'),
    ('    6: -0.0426\n    7: 0.0426\n', '', 'tag.places')])
def test_missing_number_is_named(tmp_path, old, new, where):
    with pytest.raises(ValueError, match=re.escape(where)):
        settings.load(changed(tmp_path, old, new))


def test_tags_come_only_from_measured_file(tmp_path):
    measured = settings.load(changed(tmp_path, '', ''))
    assert settings.tag_params(measured) == {
        'size': 0.0494, 'tag.ids': [6, 7], 'tag.frames': ['tag_6', 'tag_7'], 'tag.sizes': [0.0494] * 2}
    assert settings.target_params(measured) == {
        'ids': [6, 7], 'places': [-0.0426, 0.0426], 'black_edge': 0.0494}
    assert settings.view_params(measured)['tag_half_width'] == pytest.approx(0.0426 + 0.0494 * 5 / 8)


@pytest.mark.parametrize('display, answer', [(None, 'false'), ('', 'false'), ('localhost:10.0', 'true')])
def test_windows_open_only_with_a_screen(monkeypatch, display, answer):
    monkeypatch.delenv('WAYLAND_DISPLAY', raising=False)
    monkeypatch.delenv('DISPLAY', raising=False)
    if display is not None:
        monkeypatch.setenv('DISPLAY', display)
    assert settings.has_screen() == answer


def test_no_second_micro_ros_agent():
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as agent:
        agent.bind(('', 0))
        port = agent.getsockname()[1]
        assert settings.needs_agent(port) == 'false'
    assert settings.needs_agent(port) == 'true'


def test_merged_nav2_file_keeps_the_rest(tmp_path):
    base, extra = tmp_path / 'base.yaml', tmp_path / 'extra.yaml'
    base.write_text('a: {ros__parameters: {keep: "[1, 2]", change: 0.25, sub: {x: 1.0}}}\nb: {c: 1}\n')
    extra.write_text('a: {ros__parameters: {change: 0.1, sub: {y: 2.0}}}\n')
    out = yaml.safe_load(Path(settings.merged_file(base, extra)).read_text())
    assert out == {'a': {'ros__parameters': {'keep': '[1, 2]', 'change': 0.1,
                                             'sub': {'x': 1.0, 'y': 2.0}}}, 'b': {'c': 1}}


def test_measure_averages_and_prints_lines_to_paste():
    rng = np.random.default_rng(2)
    # Tag tren tuong truoc mat truc -x cua base_link: z cua tag huong ve +x, y huong len.
    flat = np.array([[0, 0, 1], [1, 0, 0], [0, 1, 0]], float)
    rows = []
    for _ in range(measure.SAMPLES):
        m = matrix((-1.5, 0.02, -0.039) + rng.normal(0, 0.001, 3), (0, 0, 0, 1))
        m[:3, :3] = flat
        rows.append(m)
    text = '\n'.join(measure.report({measure.CAMERA: rows, 'base_link': rows, 'map': rows}, 0.5))
    assert re.search(r'cách tường (0\.999|1\.00[01]) m', text)
    assert re.search(r'map_x: -1\.(499|500)\d', text) and 'map_yaw: 0.0000' in text
    few = {measure.CAMERA: rows[:3], 'base_link': [], 'map': []}
    assert '3/30' in measure.report(few, 0.5)[0]


def test_finds_a_running_nav2_of_the_same_domain(tmp_path, monkeypatch):
    program = tmp_path / 'nav2_map_server' / 'map_server'
    program.parent.mkdir()
    shutil.copy(shutil.which('sleep'), program)
    monkeypatch.setenv('ROS_DOMAIN_ID', '199')
    assert not settings.nav2_running()
    process = subprocess.Popen([str(program), '20'])
    try:
        time.sleep(0.2)
        assert settings.nav2_running()
        monkeypatch.setenv('ROS_DOMAIN_ID', '198')
        assert not settings.nav2_running()
    finally:
        process.kill()
        process.wait()
