"""Xem camera do sau dang thay gi khi xe dung yen. Khong gui lenh chay, khong can Nav2 hay dock_node.

    ros2 run yumi_apriltag_real depth_check

Can camera.launch.py dang chay. In moi giay mot dong, Ctrl+C de thoat. Dung de kiem tra ba thu:
san trong thi co bao nham vat khong, dat hop thap sau xe thi co thay khong, camera co bi chuc hay nghieng khong.
"""
from math import degrees
from pathlib import Path

import numpy as np
import rclpy
import tf2_ros
import yaml
from ament_index_python.packages import get_package_share_directory
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image

from yumi_apriltag_real import settings
from yumi_apriltag_real.depth_scan import DepthScan, scaled, to_metres
from yumi_apriltag_real.tag_geometry import matrix

SHARE = Path(get_package_share_directory('yumi_apriltag_real'))


class DepthCheck:
    def __init__(self, node, docking, measured):
        self.docking, self.robot, self.told = docking, measured['robot'], measured['camera']
        self.info = self.scan = self.camera = None
        self.pictures, self.last = 0, None
        self.buffer = tf2_ros.Buffer()
        self.listener = tf2_ros.TransformListener(self.buffer, node)
        topic = docking['depth.topic']
        node.create_subscription(CameraInfo, f'{topic}/camera_info', self.on_info, qos_profile_sensor_data)
        node.create_subscription(Image, f'{topic}/image_rect_raw', self.on_image, qos_profile_sensor_data)
        node.create_timer(1.0, self.show)

    def on_info(self, msg):
        self.info = msg

    def on_image(self, msg):
        self.pictures += 1
        if self.info is None:
            return
        if self.scan is None:
            try:
                t = self.buffer.lookup_transform('base_link', msg.header.frame_id, Time()).transform
            except tf2_ros.TransformException:
                return
            d, q = t.translation, t.rotation
            self.scan = DepthScan(scaled(self.info, msg), matrix((d.x, d.y, d.z), (q.x, q.y, q.z, q.w)),
                                  *(self.docking[f'depth.{n}'] for n in ('floor', 'clear', 'slope')))
        seen = self.scan.add(to_metres(msg.data, msg.width, msg.height, msg.step, msg.encoding))
        self.last = seen or self.last

    def show(self):
        rate, self.pictures = self.pictures, 0
        if self.last is None:
            why = ('chưa có ảnh độ sâu: camera.launch.py có đang chạy không, depth.use có đang là true không?'
                   if not rate else 'có ảnh nhưng chưa biết camera nằm đâu trên xe (thiếu TF hoặc camera_info)')
            return print(why, flush=True)
        points, missing = self.last
        print(' | '.join((f'{rate:2d} ảnh/s', f'không đo được {missing:3.0%}', self.floor(), self.nearest(points))),
              flush=True)

    def floor(self):
        """San dung ra cao 0 o moi noi. Doc ra bi doc la camera dang chuc hay nghieng so voi measured.yaml."""
        found = self.scan.floor_tilt()
        if found is None:
            return 'không thấy đủ sàn'
        height, down, side = found
        return (f'sàn cao {height * 100:+.1f} cm, camera {"chúc" if down > 0 else "ngóc"} {abs(degrees(down)):.1f}°, '
                f'nghiêng {degrees(side):+.1f}° (khai đúng là pitch: {self.told["pitch"] + down:.3f}, '
                f'roll: {self.told["roll"] + side:.3f})')

    def nearest(self, points):
        """Vat gan nhat nam trong be ngang than xe."""
        behind = -points[:, 0] - self.robot['tail']
        ahead = np.abs(points[:, 1]) < self.robot['half_width']
        if not ahead.any():
            return 'sau xe trống'
        i = np.flatnonzero(ahead)[behind[ahead].argmin()]
        side = 'trái' if points[i, 1] > 0 else 'phải'
        return f'vật gần nhất: cách đuôi {behind[i]:.2f} m, {abs(points[i, 1]):.2f} m bên {side} xe'


def main():
    rclpy.init()
    node = rclpy.create_node('depth_check')
    docking = yaml.safe_load((SHARE / 'config' / 'docking.yaml').read_text(encoding='utf-8'))['/**']['ros__parameters']
    measured = node.declare_parameter('measured_file', str(SHARE / 'config' / 'measured.yaml')).value
    DepthCheck(node, docking, settings.load(measured))
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
