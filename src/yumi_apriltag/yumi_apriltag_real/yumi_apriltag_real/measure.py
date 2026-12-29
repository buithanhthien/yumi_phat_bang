"""Do tag bang camera khi xe dung yen, in ra so da lay trung binh. Khong gui lenh chay.

    ros2 run yumi_apriltag_real measure

Can camera.launch.py dang chay. Dong "tren map" can them robot dang dinh vi (AMCL).
"""
import math
import sys
import time
from pathlib import Path

import numpy as np
import rclpy
import tf2_ros
from ament_index_python.packages import get_package_share_directory
from rclpy.time import Time

from yumi_apriltag_real import settings
from yumi_apriltag_real.tag_geometry import matrix, robot_pose, wall_tag
from yumi_apriltag_real.tag_watch import side_and_turn

TAG, CAMERA = 'dock_tag', 'camera_color_optical_frame'
SAMPLES = 30                    # so lan doc it nhat o moi khung
FIRST, LAST = 5.0, 15.0         # s: cho lan doc dau tien; cho toi da


def collect(node, buffer):
    """{khung: [ma tran 4x4 cua tag trong khung do]}, moi anh mot lan doc.

    AMCL ghi gio TF cua no som truoc vai giay, nen khung map co so do tre hon hai khung kia.
    """
    found = {CAMERA: [], 'base_link': [], 'map': []}
    last, start = None, time.monotonic()
    while True:
        waited = time.monotonic() - start
        if waited > LAST or all(len(rows) >= SAMPLES or (not rows and waited > FIRST)
                                for rows in found.values()):
            return found
        rclpy.spin_once(node, timeout_sec=0.05)
        try:
            stamp = buffer.lookup_transform(CAMERA, TAG, Time()).header.stamp
        except tf2_ros.TransformException:
            continue
        if stamp == last or (node.get_clock().now() - Time.from_msg(stamp)).nanoseconds > 5e8:
            continue
        last = stamp
        for frame, rows in found.items():
            try:
                t = buffer.lookup_transform(frame, TAG, Time()).transform
            except tf2_ros.TransformException:
                continue
            d, q = t.translation, t.rotation
            rows.append(matrix((d.x, d.y, d.z), (q.x, q.y, q.z, q.w)))


def mean(rows):
    """Trung binh vi tri va goc. Tra ve (ma tran, do dao dong vi tri tinh bang m)."""
    rows = np.array(rows)
    u, _, v = np.linalg.svd(rows[:, :3, :3].mean(axis=0))       # ma tran xoay gan trung binh nhat
    out = np.eye(4)
    out[:3, :3], out[:3, 3] = u @ v, rows[:, :3, 3].mean(axis=0)
    return out, float(rows[:, :3, 3].std(axis=0).max())


def report(found, tail):
    """Cac dong chu in ra cho nguoi dung."""
    if len(found[CAMERA]) < SAMPLES:
        return [f'Chỉ đọc được tag {len(found[CAMERA])}/{SAMPLES} lần. '
                'Xem cửa sổ camera có báo THẤY TAG không rồi đo lại.']
    m, shake = mean(found[CAMERA])
    x, y, z = m[:3, 3]
    lines = [f'Trung bình {len(found[CAMERA])} ảnh, xe đứng yên (vị trí rung {shake * 1000:.1f} mm)', '',
             'Từ camera (mắt màu) tới tag:',
             f'  z = {z:.3f} m ra trước, x = {x:+.3f} m sang phải ảnh, y = {y:+.3f} m xuống dưới']
    if len(found['base_link']) < SAMPLES:
        return lines + ['', 'Chưa có vị trí camera trên xe: camera.launch.py có đang chạy không?']
    m, _ = mean(found['base_link'])
    x, y, z = m[:3, 3]
    gap, lateral, yaw = robot_pose(np.eye(4), wall_tag(m), tail)
    side, turn = side_and_turn((gap, lateral, yaw))
    lines += ['', 'Từ base_link tới tag (dùng cho bước 4):',
              f'  x = {x:+.4f}   y = {y:+.4f}   z = {z:+.4f}',
              f'  đuôi xe cách tường {gap:.3f} m, lệch {side}, xoay {turn} ({math.degrees(yaw):+.2f}°)']
    if len(found['map']) < SAMPLES:
        return lines + ['', 'Chưa có tag trên map: robot chưa định vị (chưa bấm 2D Pose Estimate?)']
    m, shake = mean(found['map'])
    x, y, _, yaw = wall_tag(m)
    return lines + ['', f'Tag trên map (rung {shake * 1000:.1f} mm). Dán vào mục tag của measured.yaml:',
                    f'  map_x: {x:.4f}', f'  map_y: {y:.4f}', f'  map_yaw: {yaw:.4f}']


def main():
    rclpy.init()
    node = rclpy.create_node('measure_tag')
    default = Path(get_package_share_directory('yumi_apriltag_real')) / 'config' / 'measured.yaml'
    tail = settings.load(node.declare_parameter('measured_file', str(default)).value)['robot']['tail']
    buffer = tf2_ros.Buffer()
    tf2_ros.TransformListener(buffer, node)
    try:
        found = collect(node, buffer)
    except KeyboardInterrupt:
        return
    print('\n'.join(report(found, tail)))
    node.destroy_node()
    rclpy.try_shutdown()
    sys.exit(len(found[CAMERA]) < SAMPLES)


if __name__ == '__main__':
    main()
