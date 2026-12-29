"""Danh sach vi tri pre-dock nguoi dung da luu, doc lap voi Qt va ROS.

File YAML, sua tay duoc:
    P1: {x: -0.60, y: 0.63, yaw: -1.57, map: X5_19102026}      # base_link tren map: m, m, rad
Dong khong ghi map van dung duoc: cua so docking khong biet ten map, robot_ui thi hoi roi ghi them vao.
"""
from math import isfinite
from pathlib import Path

import yaml

NUMBERS = ('x', 'y', 'yaw')


def load(path):
    """{ten: {x, y, yaw, va map neu co}}. Chua co file thi la danh sach rong; file hong thi ValueError."""
    path = Path(path).expanduser()
    if not path.exists():
        return {}
    try:
        data = yaml.safe_load(path.read_text()) or {}
        poses = {str(name): {k: float(pose[k]) for k in NUMBERS} for name, pose in data.items()}
        for name, pose in data.items():
            if pose.get('map'):
                poses[str(name)]['map'] = str(pose['map'])
    except (yaml.YAMLError, AttributeError, KeyError, TypeError, ValueError) as error:
        raise ValueError(f'{path}: {error}') from error
    if not all(isfinite(pose[k]) for pose in poses.values() for k in NUMBERS):
        raise ValueError(f'{path}: co so khong hop le')
    return poses


def save(path, poses):
    path = Path(path).expanduser()
    path.parent.mkdir(parents=True, exist_ok=True)
    rounded = {name: {k: round(float(v), 4) if k in NUMBERS else v for k, v in pose.items()}
               for name, pose in poses.items()}
    text = yaml.safe_dump(rounded, sort_keys=False, default_flow_style=None) if rounded else ''
    path.write_text('# Pre-dock da luu tu cua so docking: base_link tren map (m, m, rad)\n' + text)


def next_name(poses):
    """P1, P2... lay so lon nhat dang co cong 1, de khong dat trung ten."""
    used = [int(name[1:]) for name in poses if name[:1] == 'P' and name[1:].isdigit()]
    return f'P{max(used, default=0) + 1}'
