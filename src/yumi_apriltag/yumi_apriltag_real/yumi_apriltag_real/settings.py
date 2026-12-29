"""Doc file so do va doi thanh tham so cho cac node. Launch that va launch mo phong dung chung."""
import os
import socket
import tempfile
from math import isfinite
from pathlib import Path

import yaml

NEEDED = {'camera': ('x', 'y', 'z', 'roll', 'pitch', 'yaw'),
          'tag': ('black_edge',),
          'robot': ('tail', 'half_length', 'half_width')}
ON_MAP = ('map_x', 'map_y', 'map_yaw')
# Anh nho mot nua cho cua so va RViz. Anh lon chi di trong bo nho cua tien trinh camera.
SMALL_IMAGE = ('/camera/camera/color/image_raw', '/camera/camera/color/small/image_raw')


def has_screen():
    """'true' neu mo duoc cua so. Vao bang ssh (khong -X) thi khong co man hinh nao."""
    return 'true' if os.environ.get('DISPLAY') or os.environ.get('WAYLAND_DISPLAY') else 'false'


def needs_agent(port=8888):
    """'false' neu cong UDP cua micro-ROS agent da co chuong trinh giu (vd. microros_agent.service)."""
    with socket.socket(socket.AF_INET, socket.SOCK_DGRAM) as probe:
        try:
            probe.bind(('', port))
        except OSError:
            return 'false'
    return 'true'


def nav2_running():
    """True neu Nav2 dang chay tren may nay (robot_ui hoac terminal khac)."""
    return running('/nav2_map_server/map_server', '/nav2_bt_navigator/bt_navigator')


def dock_node_running():
    """True neu node docking dang chay tren may nay (robot_ui hoac terminal khac)."""
    return running('/yumi_apriltag_real/dock_node')


def running(*programs):
    """True neu may nay dang chay mot trong cac chuong trinh nay, cung ROS_DOMAIN_ID.

    Nhin tien trinh chu khong hoi mang ROS: mang co luc can 3 s moi thay node, thay cham la mo hai lan.
    """
    domain = os.environ.get('ROS_DOMAIN_ID') or '0'
    for process in Path('/proc').glob('[0-9]*'):
        try:
            words = (process / 'cmdline').read_bytes().split(b'\0')[:2]     # node Python: "python3 <file>"
            if not any(word.decode().endswith(programs) for word in words):
                continue
            env = (process / 'environ').read_bytes().split(b'\0')
        except (OSError, UnicodeDecodeError):       # tien trinh vua tat, hoac cua nguoi dung khac
            continue
        theirs = [e[14:].decode() for e in env if e.startswith(b'ROS_DOMAIN_ID=')]
        if ((theirs and theirs[0]) or '0') == domain:
            return True
    return False


def uses_depth(docking_file):
    """'true' neu docking.yaml bao dung do sau cua camera: camera va dock_node cung theo mot cong tac nay."""
    data = yaml.safe_load(Path(docking_file).read_text(encoding='utf-8'))
    return str(bool(data['/**']['ros__parameters']['depth.use'])).lower()


def number(path, data, group, name):
    value = (data.get(group) or {}).get(name)
    if isinstance(value, bool) or not isinstance(value, (int, float)) or not isfinite(value):
        raise ValueError(f'{path}: {group}.{name} đang là "{value}", cần một con số')
    return float(value)


def tag_places(path, data):
    """{ID: tam tag cach diem lui vao bao nhieu m, phai la so duong}."""
    places = (data.get('tag') or {}).get('places')
    if not isinstance(places, dict) or not places or not all(type(i) is int for i in places):
        raise ValueError(f'{path}: tag.places đang là "{places}", cần các dòng dạng "6: -0.042"')
    return {i: number(path, data['tag'], 'places', i) for i in places}


def load(path):
    """{'camera': {...}, 'tag': {...}, 'robot': {...}}. Thieu so nao thi ValueError ghi ro so do.

    Rieng cho dan tag tren map duoc phep de trong: khi do tag khong co ba khoa map_*.
    """
    data = yaml.safe_load(Path(path).read_text(encoding='utf-8')) or {}
    out = {group: {name: number(path, data, group, name) for name in names}
           for group, names in NEEDED.items()}
    out['tag']['places'] = tag_places(path, data)
    if any((data.get('tag') or {}).get(name) is not None for name in ON_MAP):
        out['tag'].update({name: number(path, data, 'tag', name) for name in ON_MAP})
    return out


def on_map(measured):
    return 'map_x' in measured['tag']


def view_params(measured):
    """Tham so cho cua so xem tag."""
    edge, places = measured['tag']['black_edge'], measured['tag']['places']
    return {'tail_offset': measured['robot']['tail'], 'tag_edge': edge,
            # tu diem lui vao toi mep ngoai cung cua to giay, tinh ca mot o vien trang
            'tag_half_width': max(abs(x) for x in places.values()) + edge * 5 / 8}


def dock_params(measured):
    """Tham so cho dock_node va dock_panel. Chua do cho dan tag tren map thi khong co tag_map.*"""
    tag, robot = measured['tag'], measured['robot']
    place = {f'tag_map.{k}': tag[f'map_{k}'] for k in ('x', 'y', 'yaw')} if on_map(measured) else {}
    return {**view_params(measured), **place,
            'footprint.half_length': robot['half_length'],
            'footprint.half_width': robot['half_width']}


def tag_params(measured):
    """Tham so cho apriltag_node: chi nhan cac tag da khai trong tag.places."""
    edge, ids = measured['tag']['black_edge'], list(measured['tag']['places'])
    return {'size': edge, 'tag.ids': ids, 'tag.frames': [f'tag_{i}' for i in ids],
            'tag.sizes': [edge] * len(ids)}


def target_params(measured):
    """Tham so cho tag_target, node doi cac tag thanh khung dock_tag."""
    tag = measured['tag']
    return {'ids': list(tag['places']), 'places': list(tag['places'].values()),
            'black_edge': tag['black_edge']}


def poses_file(path):
    """Danh sach pre-dock da luu nam canh file so do, trong src (build bang --symlink-install)."""
    return str(Path(path).resolve().with_name('predock_saved.yaml'))


def merge(base, extra):
    """Ban sao cua base voi cac gia tri cua extra de len. Hai dict long nhau."""
    out = dict(base)
    for key, value in extra.items():
        out[key] = merge(out.get(key) or {}, value) if isinstance(value, dict) else value
    return out


def merged_file(base, extra):
    """Ghep hai file tham so ROS thanh mot file tam, vi NAV2_BRINGUP chi nhan mot file."""
    data = merge(*(yaml.safe_load(Path(p).read_text(encoding='utf-8')) for p in (base, extra)))
    with tempfile.NamedTemporaryFile('w', prefix='yumi_docking_nav2_', suffix='.yaml',
                                     delete=False, encoding='utf-8') as f:
        yaml.safe_dump(data, f, sort_keys=False, allow_unicode=True)
    return f.name
