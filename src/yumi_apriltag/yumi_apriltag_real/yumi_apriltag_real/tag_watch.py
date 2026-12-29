"""Theo doi tag cho cua so docking va cot Docking cua robot_ui. Khong phu thuoc Qt.

on_detections, on_info nhan ban tin ROS. look() duoc goi deu dan de biet con thay tag khong va duoi xe
dang cach tuong bao nhieu. Cho dan tag duoc nho trong odom, nen luc mat tag van tinh duoc.
"""
import math
import time
from typing import NamedTuple

import tf2_ros
from rclpy.time import Time

from yumi_apriltag_real.tag_geometry import blend, matrix, robot_pose, wall_tag, why_lost

LOST_FRAMES = 3         # so khung hinh lien tiep khong co tag thi coi la mat
STALE = 1.0             # s khong co khung hinh nao: loi du lieu, khong phai mat tag


def side_and_turn(pose):
    """Do lech ngang va goc xoay viet thanh chu, nhin tu phia xe vao tuong."""
    degrees = math.degrees(pose[2])
    return (f'{abs(pose[1]):.2f} m {"phải" if pose[1] > 0 else "trái"}',
            f'{abs(degrees):.0f}° {"trái" if degrees > 0 else "phải"}')


class Sight(NamedTuple):
    state: str              # WAIT chua co camera, STALE camera ngung gui, SEEN thay tag, LOST mat tag
    reason: str = ''        # vi sao khong thay tag
    pose: tuple = None      # (duoi cach tuong, lech ngang, goc lech)
    news: str = ''          # dong nhat ky, chi co luc vua doi giua thay va mat


class TagWatch:
    def __init__(self, buffer, tail, tag_half, fixed_frame='odom', tag_frame='dock_tag'):
        self.buffer, self.tail, self.tag_half = buffer, tail, tag_half
        self.fixed_frame, self.tag_frame = fixed_frame, tag_frame
        self.info = self.camera_frame = None
        self.corners, self.misses, self.frame_at = [], LOST_FRAMES, None    # corners: 4 goc moi tag
        self.tag, self.tag_stamp = None, None           # vi tri tag da nho, trong fixed_frame
        self.seen, self.pose_seen = None, None          # tu the luc thay tag lan cuoi

    # ---------- ban tin ROS ----------
    def on_info(self, msg):
        self.info = msg

    def on_detections(self, msg):
        # apriltag_ros gui mot ban tin cho MOI khung hinh, ke ca khi khong thay tag nao.
        self.frame_at = time.monotonic()
        # Trong do chi co cac tag da khai trong measured.yaml.
        self.misses = 0 if msg.detections else self.misses + 1
        if msg.detections:
            self.corners = [[(p.x, p.y) for p in d.corners] for d in msg.detections]

    # ---------- ket qua ----------
    def look(self):
        if self.frame_at is None:
            return Sight('WAIT')
        if time.monotonic() - self.frame_at > STALE:
            return Sight('STALE')
        seen = self.misses < LOST_FRAMES
        pose, measured = None, False
        try:
            if seen:
                fixed_tag, stamp = self.lookup(self.tag_frame)
                if stamp != self.tag_stamp:
                    self.tag_stamp = stamp
                    # Vua thay lai thi lay so do moi, vi odom co the da troi.
                    self.tag = blend(self.tag if self.seen else None, wall_tag(fixed_tag), 0.3)
                    self.pose_seen = self.robot_pose()
                    measured = True
            if self.tag:
                pose = self.robot_pose()
        except tf2_ros.TransformException:
            pass
        reason = '' if seen else 'chưa thấy tag lần nào' if self.tag is None else self.explain()
        news = ''
        # TF cua tag den sau /detections mot chut: doi co so do moi roi moi ghi THAY TAG.
        if seen != self.seen and (measured or not seen):
            self.seen, news = seen, self.line(seen, reason)
        return Sight('SEEN' if seen else 'LOST', reason, pose, news)

    def lookup(self, frame):
        t = self.buffer.lookup_transform(self.fixed_frame, frame, Time())
        p, q = t.transform.translation, t.transform.rotation
        return matrix((p.x, p.y, p.z), (q.x, q.y, q.z, q.w)), t.header.stamp

    def robot_pose(self):
        return robot_pose(self.lookup('base_link')[0], self.tag, self.tail)

    def explain(self):
        if self.info is None or self.camera_frame is None:
            return ''
        try:
            camera, _ = self.lookup(self.camera_frame)
        except tf2_ros.TransformException:
            return ''
        return why_lost(camera, self.tag, self.info.k, self.info.width, self.info.height,
                        self.tag_half)

    def line(self, seen, reason):
        text = 'THẤY TAG' if seen else 'MẤT TAG '
        if self.pose_seen:
            side, turn = side_and_turn(self.pose_seen)
            text += f'  cách tường {self.pose_seen[0]:.2f} m, lệch {side}, xoay {turn}'
        return f'{text}  ({reason})' if reason else text
