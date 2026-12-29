"""Test phan do sau: anh do sau tinh tay (san, tuong, hop) phai doi ra dung cho co vat thap."""
from math import cos, sin

import numpy as np
import pytest

from yumi_apriltag_real.depth_scan import DepthScan, to_metres

K = np.array([[113.0, 0.0, 106.0], [0.0, 113.0, 60.0], [0.0, 0.0, 1.0]])
SHAPE = 120, 212
FLOOR = 0.155                       # base_link cao hon san
WALL = -1.40                        # x cua mat tuong trong base_link: duoi xe cach tuong 0,9 m


def camera(pitch=0.0):
    """Camera o duoi xe, nhin ra sau, cao 9,5 cm. pitch > 0: chuc xuong."""
    c, s = cos(pitch), sin(pitch)
    m = np.eye(4)
    # cot: sang phai anh = +y, xuong duoi anh, nhin ra sau = -x
    m[:3, :3] = np.array([[0.0, s, -c], [1.0, 0.0, 0.0], [0.0, -c, -s]])
    m[:3, 3] = -0.505, -0.0175, -0.060
    return m


def photo(boxes=(), pose=camera()):
    """Anh do sau cua san, tuong va cac hop (x1, x2, y1, y2, cao) trong base_link."""
    v, u = np.mgrid[0:SHAPE[0], 0:SHAPE[1]]
    rays = np.stack(((u - K[0, 2]) / K[0, 0], (v - K[1, 2]) / K[1, 1], np.ones(SHAPE)), axis=-1) @ pose[:3, :3].T
    start = pose[:3, 3]
    with np.errstate(divide='ignore', invalid='ignore'):
        depth = np.minimum(np.where(rays[..., 2] < 0, (-FLOOR - start[2]) / rays[..., 2], np.inf),
                           np.where(rays[..., 0] < 0, (WALL - start[0]) / rays[..., 0], np.inf))
        for x1, x2, y1, y2, top in boxes:
            sides = [(np.array(side) - start) / rays for side in ((x1, y1, -FLOOR), (x2, y2, top - FLOOR))]
            near, far = np.minimum(*sides).max(axis=-1), np.maximum(*sides).min(axis=-1)
            depth = np.where((near < far) & (near > 0), np.minimum(depth, near), depth)
    return depth.astype(np.float32)


def scan(*photos):
    seen, result = DepthScan(K, camera(), FLOOR, 0.03, 0.026), None
    for image in photos:
        result = seen.add(image)
    return result


def before_wall(points):
    return points[points[:, 0] > WALL + 0.05]


@pytest.mark.parametrize('pitch', [-0.05, 0.0, 0.05])
def test_bare_floor_is_clear_even_when_the_camera_is_tilted(pitch):
    points, missing = scan(*[photo(pose=camera(pitch))] * 3)
    assert len(before_wall(points)) == 0 and missing == 0.0
    assert points[:, 0].min() == pytest.approx(WALL, abs=0.06)      # tuong thi van thay


@pytest.mark.parametrize('top', [0.06, 0.10])
def test_low_box_is_seen_where_it_is(top):
    """Hop cao 6 cm va 10 cm, tia lidar o 14 cm bay qua dau, nam cach duoi 0,4 m ben trai."""
    points = before_wall(scan(*[photo([(-1.10, -0.90, 0.05, 0.25, top)])] * 3)[0])
    assert len(points) > 10
    front = points[points[:, 0] > -0.92]
    assert front[:, 0] == pytest.approx(-0.90, abs=0.01)
    assert points[:, 1].min() == pytest.approx(0.05, abs=0.02) and points[:, 1].max() < 0.26


def test_a_flash_in_one_picture_is_ignored():
    clear, box = photo(), photo([(-1.10, -0.90, 0.05, 0.25, 0.10)])
    assert scan(clear, box) is None                                 # chua du ba anh thi chua biet
    assert len(before_wall(scan(clear, box, clear)[0])) == 0
    assert len(before_wall(scan(clear, box, box)[0])) > 10


def test_no_depth_is_not_the_same_as_clear():
    points, missing = scan(*[np.zeros(SHAPE, np.float32)] * 3)
    assert len(points) == 0 and missing == 1.0


def test_both_image_formats_become_metres():
    real = np.array([[0, 500, 1200, 7]], np.uint16)                 # RealSense: mm, dong anh co the dem them
    assert to_metres(real.tobytes(), 3, 1, 8, '16UC1')[0] == pytest.approx([0.0, 0.5, 1.2])
    simulated = np.array([[np.inf, 0.5, np.nan]], np.float32)       # Gazebo: m, vo cuc = khong do duoc
    assert to_metres(simulated.tobytes(), 3, 1, 12, '32FC1')[0] == pytest.approx([0.0, 0.5, 0.0])


@pytest.mark.parametrize('pitch', [-0.03, 0.0, 0.03])
def test_floor_tells_how_much_the_camera_is_tilted(pitch):
    seen = DepthScan(K, camera(), FLOOR, 0.03, 0.026)
    for _ in range(3):
        seen.add(photo(pose=camera(pitch)))
    height, down, side = seen.floor_tilt()
    assert height == pytest.approx(0.0, abs=0.002) and down == pytest.approx(pitch, abs=0.002)
    assert side == pytest.approx(0.0, abs=0.002)
