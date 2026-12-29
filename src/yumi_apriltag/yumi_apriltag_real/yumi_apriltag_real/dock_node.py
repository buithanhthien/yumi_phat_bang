"""Docking cho Yumi: Nav2 toi pre-dock -> tim tag -> lui theo duong bac 5 -> dung.

Bat dau: ros2 service call /dock/start std_srvs/srv/Trigger
         hoac gui PoseStamped (frame map) vao /dock/start_from de tu chon cho pre-dock
Huy:     ros2 service call /dock/cancel std_srvs/srv/Trigger
Xem:     ros2 topic echo /dock/state   (NAVIGATE, SEARCH, FACE, REVERSE, WAIT, ALIGN, DOCKED, FAILED...)
         /dock/status: JSON {clock, state, attempt, max_attempts, text, reason}, cua so docking doc cai nay
"""
import json
import os
import time
from math import copysign, cos, degrees, hypot, sin

import numpy as np
import rclpy
import tf2_ros
from action_msgs.msg import GoalStatus
from apriltag_msgs.msg import AprilTagDetectionArray
from geometry_msgs.msg import PoseStamped, Twist
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import Odometry, Path
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image, LaserScan
from std_msgs.msg import String
from std_srvs.srv import Trigger

from yumi_apriltag_real.depth_scan import DepthScan, scaled, to_metres
from yumi_apriltag_real.dock_geometry import (TagEstimator, before_wall, compose, dock_error, in_lane, off_body,
                                              relative, standoff, tag_bearing, tag_stays_visible, turned_back, yaw_of)
from yumi_apriltag_real.goal_tolerance import GoalTolerance
from yumi_apriltag_real.obstacle_wait import ObstacleWait
from yumi_apriltag_real.quintic import (PlanningError, plan_quintic, rotation_collision,
                                        swept_collision)
from yumi_apriltag_real.tag_geometry import matrix, wrap
from yumi_apriltag_real.tracker import TrajectoryTracker, TurnPulses, terminal_yaw_rate

MOVING = ('SEARCH', 'FACE', 'REVERSE', 'WAIT', 'ALIGN')
DONE = ('DOCKED', 'FAILED', 'CANCELLED')
PERIOD = 0.05
STILL = 0.6                  # s: cho xe dung han truoc khi do lai
ARRIVED = (0.10, 0.10)       # m, rad: coi la da toi pre-dock. Nav2 cung bi siet ve so nay luc docking
# Ma loi cua Nav2: 1xx luc chay theo duong (FollowPath), 2xx luc tim duong (ComputePathToPose)
NAV2_ERRORS = {
    102: 'mất TF, xe chưa định vị được', 104: 'bị vật cản chặn quá lâu',
    105: 'xe không nhúc nhích được', 106: 'sát vật cản quá, không chạy tiếp được',
    202: 'mất TF, xe chưa định vị được', 203: 'xe đang nằm ngoài map, hãy đặt lại 2D Pose',
    204: 'pre-dock nằm ngoài map', 205: 'xe đang đứng sát vật cản quá',
    206: 'chỗ pre-dock đang có vật cản', 208: 'không có đường nào tới pre-dock'}


def to_matrix(t):
    d, q = t.transform.translation, t.transform.rotation
    return matrix((d.x, d.y, d.z), (q.x, q.y, q.z, q.w))


def facing(t):
    """Vi tri va huong truc z (huong nhin cua camera, huong tu tuong ra cua tag)."""
    m = to_matrix(t)
    return {'x': float(m[0, 3]), 'y': float(m[1, 3]), 'yaw': float(np.arctan2(m[1, 2], m[0, 2]))}


class DockNode(Node):
    def __init__(self):
        super().__init__('dock_node', automatically_declare_parameters_from_overrides=True)
        self.state, self.attempt, self.reason = 'IDLE', 0, ''
        self.base = self.base_stamp = None      # base_link trong odom
        self.obstacles = np.empty((0, 2))       # diem lidar trong odom
        self.scan_stamp = None
        self.low = np.empty((0, 2))             # diem camera do sau thay, trong odom. None = chua du anh
        self.low_stamp, self.missing = None, 0.0    # missing: phan anh khong do duoc do sau
        self.depth = None                       # DepthScan, dung khi co anh dau tien
        self.depth_info = None
        self.tag = TagEstimator()
        self.tag_seen = None                    # luc thay tag gan nhat
        self.tag_stamp = None
        self.camera = None                      # camera trong base_link (x, y, huong nhin)
        self.goal_handle, self.nav_id = None, 0
        self.tolerance = GoalTolerance(self, ARRIVED)
        self.known_tag_map = None               # vi tri tag tren map, do duoc bang camera
        self.chosen = None                      # pre-dock nguoi dung chon (map); None = chuan
        self.path = None                        # duong lui cua lan thu nay, None = chua lap duoc duong nao
        self.foot_room = 0.0                    # chua them moi ben duong lui cho ban chan, xem follow()
        self.speed, self.pulses = [0.0, 0.0], TurnPulses()
        self.log = None                         # file so lieu cua lan bam DOCK
        self.clock_ahead = 0.0                  # mo phong khong co wheel_topic nen luon la 0
        self.buffer = tf2_ros.Buffer()
        self.listener = tf2_ros.TransformListener(self.buffer, self)
        self.nav = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.cmd = self.create_publisher(Twist, self.p('dock_cmd_topic'), 1)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.state_pub = self.create_publisher(String, '/dock/state', latched)
        history = QoSProfile(depth=30, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.status_pub = self.create_publisher(String, '/dock/status', history)
        self.path_pub = self.create_publisher(Path, '/dock/path', latched)
        self.create_subscription(Odometry, self.p('odom_topic'), self.on_odom, 10)
        self.create_subscription(Odometry, self.p('wheel_topic'), self.on_wheel,
                                 qos_profile_sensor_data)
        self.create_subscription(AprilTagDetectionArray, '/detections', self.on_detections,
                                 qos_profile_sensor_data)
        self.create_subscription(LaserScan, self.p('scan_topic'), self.on_scan,
                                 qos_profile_sensor_data)
        if self.p('depth.use'):
            topic = self.p('depth.topic')
            self.create_subscription(CameraInfo, f'{topic}/camera_info', self.on_depth_info,
                                     qos_profile_sensor_data)
            self.create_subscription(Image, f'{topic}/image_rect_raw', self.on_depth,
                                     qos_profile_sensor_data)
        self.create_subscription(PoseStamped, '/dock/start_from', self.on_start_from, 1)
        self.create_service(Trigger, '/dock/start', self.on_start)
        self.create_service(Trigger, '/dock/cancel', self.on_cancel)
        self.create_timer(PERIOD, self.tick)
        self.publish_state()

    # ---------- tien ich ----------
    def p(self, name):
        return self.get_parameter(name).value

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def limits(self, margin=None):
        return {'half_length': self.p('footprint.half_length'),
                'half_width': self.p('footprint.half_width'),
                'margin': self.p('footprint.margin') if margin is None else margin}

    def publish_state(self, text=''):
        self.state_pub.publish(String(data=self.state))
        self.status_pub.publish(String(data=json.dumps({
            'clock': time.strftime('%H:%M:%S'), 'state': self.state, 'attempt': self.attempt,
            'max_attempts': self.p('max_attempts'), 'text': text, 'reason': self.reason}, ensure_ascii=False)))

    def enter(self, state, text=''):
        self.state, self.since = state, self.now()
        self.publish_state(text)
        self.get_logger().info(f'[lần {self.attempt}] {state}' + (f': {text}' if text else ''))
        if state in DONE:
            self.tolerance.restore()
            self.record(0.0, 0.0)           # dong cuoi cua file csv la ket qua

    def warn(self, text):
        self.publish_state(text)
        self.get_logger().warn(f'[lần {self.attempt}] {text}')

    def drive(self, v, w):
        """Gui lenh co gioi han gia toc (0,15 m/s2 va 0,60 rad/s2), doi ra lenh ma banh xe lam duoc."""
        for i, (target, rate) in enumerate(((v, 0.15), (w, 0.60))):
            step = rate * PERIOD
            self.speed[i] += max(-step, min(step, target - self.speed[i]))
        slowest = self.p('min_linear_speed')
        if v == 0.0 and abs(self.speed[0]) <= slowest:
            self.speed[0] = 0.0
        if w == 0.0:
            self.speed[1] = 0.0
        msg = Twist()
        if self.speed[0]:
            msg.linear.x = copysign(max(abs(self.speed[0]), slowest), self.speed[0])
        msg.angular.z = float(self.pulses.shape(self.speed[1], PERIOD, self.p('min_angular_speed')))
        self.cmd.publish(msg)
        self.record(msg.linear.x, msg.angular.z)

    def record(self, v, w):
        """Ghi so lieu 20 Hz cua lan bam DOCK gan day vao file csv, de xem lai khi dock hong."""
        if self.log is None or self.base is None:
            return
        tag = self.tag.pose
        numbers = (self.now(), v, w, *self.base.values(), *tag.values(), self.clock_ahead, self.missing)
        self.log.write(','.join((self.state, str(self.attempt), *(f'{x:.4f}' for x in numbers))) + '\n')

    def open_log(self):
        folder = os.path.expanduser('~/.ros/yumi_docking')
        os.makedirs(folder, exist_ok=True)
        if self.log:
            self.log.close()
        self.log = open(os.path.join(folder, time.strftime('%Y%m%d_%H%M%S.csv')), 'w', buffering=1)
        self.log.write('state,attempt,t,cmd_v,cmd_w,x,y,yaw,tag_x,tag_y,tag_yaw,clock_ahead,depth_missing\n')

    def halt(self):
        self.speed = [0.0, 0.0]
        self.pulses.clear()
        self.cmd.publish(Twist())
        self.record(0.0, 0.0)

    # ---------- du lieu vao ----------
    def on_wheel(self, msg):
        """Gio dan tren odom banh xe som hon gio may nay bao nhieu giay. EKF giu tin lai dung chung do."""
        self.clock_ahead = Time.from_msg(msg.header.stamp).nanoseconds * 1e-9 - self.now()

    def on_odom(self, msg):
        p, q = msg.pose.pose.position, msg.pose.pose.orientation
        self.base = {'x': p.x, 'y': p.y, 'yaw': yaw_of(q)}
        self.base_stamp = self.now()

    def scan_transforms(self, header):
        """(cam bien -> base_link, base_link -> odom) dung luc do, dang ma tran.

        TF do chua ve kip thi lay TF moi nhat (xe chay cham, lech vai mm).
        """
        for stamp in (Time.from_msg(header.stamp), Time()):
            try:
                return (to_matrix(self.buffer.lookup_transform('base_link', header.frame_id, Time())),
                        to_matrix(self.buffer.lookup_transform('odom', 'base_link', stamp)))
            except tf2_ros.TransformException:
                pass
        return None

    def on_scan(self, msg):
        frames = self.scan_transforms(msg.header)
        if frames is None:
            return
        r = np.asarray(msg.ranges)
        a = msg.angle_min + np.arange(len(r)) * msg.angle_increment
        ok = np.isfinite(r) & (r > msg.range_min) & (r < min(msg.range_max, 4.0))
        local = np.column_stack((r[ok] * np.cos(a[ok]), r[ok] * np.sin(a[ok])))
        on_robot = frames[0]
        self.obstacles = self.to_odom(local @ on_robot[:2, :2].T + on_robot[:2, 3], frames[1])
        self.scan_stamp = self.now()

    def to_odom(self, points, on_floor):
        """Diem trong base_link -> odom, bo cac diem nam trong than xe."""
        inside = self.p('footprint.self_depth')
        points = off_body(points, self.p('footprint.half_length') - inside,
                          self.p('footprint.half_width') - inside)
        return points @ on_floor[:2, :2].T + on_floor[:2, 3]

    def on_depth_info(self, msg):
        self.depth_info = msg

    def on_depth(self, msg):
        """Anh do sau -> diem cac vat thap, nhu co them mot lidar nhin sat san. Chi tinh luc dang docking."""
        info = self.depth_info
        frames = self.scan_transforms(msg.header) if info and self.state in MOVING else None
        if frames is None:
            return
        if self.depth is None:
            limits = (self.p(f'depth.{name}') for name in ('floor', 'clear', 'slope'))
            self.depth = DepthScan(scaled(info, msg), frames[0], *limits)
        seen = self.depth.add(to_metres(msg.data, msg.width, msg.height, msg.step, msg.encoding))
        if seen:
            self.low, self.missing = self.to_odom(seen[0], frames[1]), seen[1]
            self.low_stamp = self.now()

    def on_detections(self, msg):
        if msg.detections and self.state in MOVING:
            self.tag_seen = self.now()

    def read_tag(self):
        """Lay so do tag moi nhat (neu co) dua vao bo trung binh. True neu co so do moi."""
        try:
            t = self.buffer.lookup_transform('odom', self.p('tag_frame'), Time())
            if self.camera is None:
                self.camera = facing(self.buffer.lookup_transform(
                    'base_link', self.p('camera_frame'), Time()))
        except tf2_ros.TransformException:
            return False
        stamp = Time.from_msg(t.header.stamp).nanoseconds * 1e-9
        if stamp == self.tag_stamp or self.now() - stamp > 0.5 or stamp < self.fresh_after:
            return False
        self.tag_stamp = stamp
        tag = facing(t)
        return self.tag.add(tag, tag_bearing(self.base, tag, self.camera)[1])

    # ---------- dich vu ----------
    def start(self, chosen):
        """Bat dau tu lan 1. Tra ve ly do neu khong bat dau duoc, '' neu duoc."""
        if self.state == 'NAVIGATE' or self.state in MOVING:
            return f'đang chạy: {self.state}'
        self.known_tag_map, refused = None, ''
        if chosen is None and self.tag_on_map() is None:
            refused = 'chưa có chỗ dán tag trên map, hãy chọn một pre-dock đã lưu'
        elif self.clock_ahead > self.p('max_clock_ahead'):
            refused = (f'chưa docking: giờ của bánh xe chạy trước {self.clock_ahead:.2f} s nên vị trí xe '
                       'tới trễ chừng đó. Xem README, mục Khi không được')
        if refused:
            self.warn(refused)
            return refused
        self.attempt, self.chosen, self.reason = 0, chosen, ''
        self.open_log()
        self.next_attempt()
        return ''

    def tag_on_map(self):
        """Cho dan tag tren map: camera da do duoc thi lay so do, chua thi lay so khai (co the None)."""
        if self.known_tag_map or not self.has_parameter('tag_map.x'):
            return self.known_tag_map
        return {k: self.p(f'tag_map.{k}') for k in ('x', 'y', 'yaw')}

    def on_start(self, _, response):
        refused = self.start(None)
        response.success, response.message = not refused, refused or 'bắt đầu docking'
        return response

    def on_start_from(self, msg):
        if msg.header.frame_id != 'map':
            return self.warn(f'pre-dock phải ở frame map, nhận được "{msg.header.frame_id}"')
        p = msg.pose.position
        self.start({'x': p.x, 'y': p.y, 'yaw': yaw_of(msg.pose.orientation)})

    def on_cancel(self, _, response):
        """Dang nghi thi khong co gi de huy: nut DUNG cua robot_ui luc nao cung goi, khong duoc mat den xanh."""
        if self.state == 'NAVIGATE' or self.state in MOVING:
            self.cancel_nav()
            self.halt()
            self.enter('CANCELLED', 'dừng theo lệnh của người điều khiển')
        response.success = True
        return response

    # ---------- Nav2 ----------
    def cancel_nav(self):
        self.nav_id += 1            # bo qua moi tra loi cua goal cu
        if self.goal_handle is not None:
            self.goal_handle.cancel_goal_async()
            self.goal_handle = None

    def next_attempt(self):
        self.attempt += 1
        self.halt()
        if self.attempt > self.p('max_attempts'):
            self.attempt -= 1
            self.enter('FAILED', f'đã thử {self.attempt} lần. Lần cuối: {self.reason}')
            return
        # Cho nguoi dung chon chi dung cho lan 1. Hong thi cac lan sau lui tu cho thang tag nhat,
        # tru khi van chua biet tag nam dau tren map.
        tag = self.tag_on_map()
        if self.chosen and (self.attempt == 1 or tag is None):
            self.predock, name = self.chosen, 'pre-dock đã chọn'
        else:
            self.predock = standoff(tag, self.p('predock_gap'), self.p('tail_offset'))
            name = 'pre-dock tính từ tag đã thấy' if self.known_tag_map else 'pre-dock chuẩn'
        self.enter('NAVIGATE', f'tới {name}: ' + 'x={x:.2f} y={y:.2f}'.format(**self.predock))
        # Hong ngay tai cho thi cho 2 s roi moi thu lai, de vat can (vd. nguoi) kip di khoi.
        self.nav_sent, self.nav_after = False, self.now() + (2.0 if self.attempt > 1 else 0.0)

    def fail(self, reason):
        self.reason = reason
        self.warn(f'không xong: {reason}')
        self.cancel_nav()
        self.next_attempt()

    def navigate(self):
        if self.now() - self.since > self.p('nav_timeout'):
            return self.fail('Nav2 không tới được pre-dock trong thời gian cho phép')
        if self.nav_sent or self.now() < self.nav_after:
            return
        if self.at_predock():       # vd. vua lai tay toi va luu dung cho nay
            return self.arrived()
        if not self.nav.server_is_ready():
            return self.wait_nav2()
        if not self.tolerance.tighten(self.now()):
            return
        goal = NavigateToPose.Goal()
        goal.pose = PoseStamped()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x, goal.pose.pose.position.y = self.predock['x'], self.predock['y']
        goal.pose.pose.orientation.z = sin(self.predock['yaw'] / 2)
        goal.pose.pose.orientation.w = cos(self.predock['yaw'] / 2)
        self.nav_sent, self.nav_id = True, self.nav_id + 1
        ticket = self.nav_id
        self.nav.send_goal_async(goal).add_done_callback(lambda f: self.on_goal(f, ticket))

    def at_predock(self):
        try:
            t = self.buffer.lookup_transform('map', 'base_link', Time()).transform
        except tf2_ros.TransformException:
            return False
        off = hypot(t.translation.x - self.predock['x'], t.translation.y - self.predock['y'])
        return off < ARRIVED[0] and abs(wrap(yaw_of(t.rotation) - self.predock['yaw'])) < ARRIVED[1]

    def wait_nav2(self):
        self.warn('Nav2 chưa sẵn sàng nhận đích, gửi lại sau 3 s')
        self.nav_sent, self.nav_after = False, self.now() + 3.0

    def on_goal(self, future, ticket):
        handle = future.result()
        if ticket != self.nav_id:
            if handle.accepted:
                handle.cancel_goal_async()
            return
        if not handle.accepted:
            return self.wait_nav2()
        self.goal_handle = handle
        handle.get_result_async().add_done_callback(lambda f: self.on_result(f, ticket))

    def on_result(self, future, ticket):
        if ticket != self.nav_id or self.state != 'NAVIGATE':
            return
        self.goal_handle = None
        status, code = future.result().status, future.result().result.error_code
        if status == GoalStatus.STATUS_CANCELED:        # vd. nut DUNG cua robot_ui: nguoi dung muon dung
            self.halt()
            return self.enter('CANCELLED', 'đích Nav2 bị hủy từ bên ngoài')
        if status != GoalStatus.STATUS_SUCCEEDED:
            why = NAV2_ERRORS.get(code) or (f'mã lỗi {code}' if code else '')
            return self.fail('Nav2 báo không tới được pre-dock' + (f': {why}' if why else ''))
        self.arrived()

    def arrived(self):
        self.tag.reset()
        self.tag_seen, self.fresh_after = None, self.now()
        self.search_yaw, self.sweep = None, [1, -1, 0]
        self.path, self.foot_room = None, 0.0
        if self.p('depth.use'):                 # anh cu cua lan truoc khong tinh; cho 1 s de co anh moi
            self.low, self.low_stamp, self.depth = None, self.now(), None
        self.enter('SEARCH', 'đứng yên nhìn tag, không thấy thì xoay 30° mỗi bên')

    # ---------- vong lap 20 Hz ----------
    def tick(self):
        if self.state == 'NAVIGATE':
            return self.navigate()
        if self.state == 'DOCKED':
            return self.watch_docked()
        if self.state not in MOVING:
            return
        now = self.now()
        self.blind = self.why_blind(now)
        if self.blind and self.state not in ('REVERSE', 'WAIT'):
            return self.fail(self.blind)
        if self.state not in ('REVERSE', 'WAIT') and now - self.since > self.p('turn_timeout'):
            return self.fail('xoay quá lâu, bánh có thể đứng im vì lệnh quá nhỏ (xem min_angular_speed)')
        self.measured = self.read_tag()
        self.visible = self.tag_seen is not None and now - self.tag_seen < self.p('tag_timeout')
        getattr(self, self.state.lower())()

    def why_blind(self, now):
        """Vi sao luc nay khong biet duong co trong khong, '' neu biet. Khong thay gi khac voi thay trong."""
        sources = [('odom', self.base_stamp), ('lidar', self.scan_stamp)]
        if self.p('depth.use'):
            sources.append(('độ sâu camera', self.low_stamp))
        for name, stamp in sources:
            if stamp is None or now - stamp > 1.0:
                return f'mất dữ liệu {name}'
        if self.state in ('REVERSE', 'WAIT') and self.missing > self.p('depth.max_missing'):
            return f'camera bị che, {self.missing:.0%} ảnh không đo được độ sâu'
        return ''

    def watch_docked(self):
        """Xe bi lai di noi khac thi khong con la da dock."""
        moved = hypot(self.base['x'] - self.docked_at['x'], self.base['y'] - self.docked_at['y'])
        if moved > 0.05 or abs(wrap(self.base['yaw'] - self.docked_at['yaw'])) > 0.10:
            self.enter('IDLE', 'xe đã rời dock')

    def turn_to(self, yaw, speed):
        """Xoay tai cho toi goc yaw. True khi toi noi. None khi vuong vat can."""
        error = wrap(yaw - self.base['yaw'])
        if abs(error) < self.p('turn_early'):       # banh con quay them mot chut sau lenh dung
            self.halt()
            return True
        self.blocker = self.first_hit(rotation_collision, self.base, error, **self.limits(0.0))
        if self.blocker:
            self.halt()
            return None
        rate = -terminal_yaw_rate(error, speed)
        self.drive(0.0, copysign(max(abs(rate), self.p('min_angular_speed')), rate))
        return False

    def search(self):
        if self.visible or self.tag.count:
            self.drive(0.0, 0.0)            # thay tag: dung lai va gom du so do
            if self.tag.ready and self.visible and self.low is not None and not any(self.speed):
                self.remember_tag()
                gap, lateral, yaw = dock_error(self.base, self.tag.pose, self.p('tail_offset'))
                seen = f'thấy tag: cách tường {gap:.2f} m, lệch {lateral:+.2f} m, xoay {degrees(yaw):+.0f}°. '
                refused = self.plan()
                if not refused:
                    return self.follow(seen)
                if self.must_wait():
                    return self.hold(self.where(self.blocker))
                return self.enter('FACE', f'{seen}Chưa lùi được từ đây vì {refused}. '
                                          'Quay đuôi thẳng vào tường rồi lập lại')
            if not self.visible and self.now() - (self.tag_seen or self.since) > 1.0:
                self.tag.reset()            # chi thoang thay: tim tiep
            return
        if self.now() - self.since < 1.5:
            return self.halt()
        if self.hidden():
            return self.hold(self.where(self.blocker))
        if self.search_yaw is None:
            self.search_yaw = self.base['yaw']
        if not self.sweep:
            return self.fail('xoay hết 30° mỗi bên vẫn không thấy tag')
        done = self.turn_to(self.search_yaw + self.sweep[0] * self.p('search_angle'),
                            self.p('search_speed'))
        if done is None:
            self.warn(f'phía này {self.where(self.blocker)}, đổi bên')
        if done or done is None:
            self.sweep.pop(0)

    def check_visible(self):
        """Dung xe khi mat tag. False neu dang mat."""
        if self.visible:
            return True
        self.drive(0.0, 0.0)
        if self.now() - (self.tag_seen or self.since) > self.p('lost_timeout'):
            self.fail('mất tag')
        return False

    def face(self):
        if not self.check_visible():
            return
        done = self.turn_to(self.tag.pose['yaw'], self.p('search_speed'))
        if done is None:
            return self.fail(f'không quay đuôi vào tường được: {self.where(self.blocker)}')
        if done:
            refused = self.plan()
            if not refused:
                return self.follow()
            if self.must_wait():
                return self.hold(self.where(self.blocker))
            self.fail(f'không lùi được: {refused}')

    def follow(self, seen=''):
        """Bat dau lui theo self.path.

        Lidar chi thay ong chan, con mui giay tho ra truoc no khoang 15 cm, va o sat hai goc duoi thi camera
        khong thay. Nen ai buoc toi canh duong lui sau luc nay thi xe cung cho. Vat da nam san o do tu truoc,
        vd. cai tu, thi khong tinh.
        """
        room, size = self.p('footprint.foot_room'), self.limits()
        beside = swept_collision(self.path, self.obstacles, start_distance=self.along(),
                                 **{**size, 'half_width': size['half_width'] + room})
        self.foot_room = 0.0 if beside else room
        self.enter('REVERSE', f'{seen}Lùi {self.path.length - self.along():.2f} m theo đường bậc 5')

    def along(self):
        """Da di duoc bao nhieu met tren duong lui."""
        return float(self.path.distance[self.tracker.index])

    def where(self, point):
        """Vat can nam dau so voi xe, de nguoi dung nhin ra ngoai la thay."""
        dx, dy = point[0] - self.base['x'], point[1] - self.base['y']
        c, s = cos(self.base['yaw']), sin(self.base['yaw'])
        ahead, left = c * dx + s * dy, -s * dx + c * dy
        return (f'vướng vật cản cách tâm xe {abs(ahead):.2f} m về {"trước" if ahead > 0 else "sau"}, '
                f'{abs(left):.2f} m bên {"trái" if left > 0 else "phải"} ({self.seen_by} thấy)')

    def first_hit(self, check, *args, room=0.0, **size):
        """Vat can dau tien ma lidar hoac camera do sau thay, None neu ca hai deu thay trong."""
        wide = {**size, 'half_width': size['half_width'] + room}
        for name, points, box in (('lidar', self.obstacles, wide), ('camera', self.low, size)):
            hit = check(*args, points, **box)
            if hit:
                self.seen_by = name
                return hit
        return None

    def plan(self):
        """Lap duong bac 5 tu cho dang dung toi dock. '' neu co duong moi, khong thi ly do."""
        self.blocker, tag = None, self.tag.pose
        goal = standoff(tag, self.p('dock_gap'), self.p('tail_offset'))
        names = ('max_lateral', 'max_heading', 'max_curvature', 'max_distance')
        try:
            path = plan_quintic(turned_back(self.base), turned_back(goal),
                                **{n: self.p(f'planning.{n}') for n in names})
        except PlanningError as error:
            return f'không lập được đường ({error})'
        if not tag_stays_visible(path, tag, self.camera, self.p('view_limit'),
                                 self.p('tag_half_width')):
            return 'đường lùi sẽ làm tag ra khỏi ảnh'
        self.blocker = self.first_hit(swept_collision, path, room=self.foot_room, **self.limits())
        if self.blocker:
            return f'đường lùi {self.where(self.blocker)}'
        self.path, self.planned_tag, self.planned_at = path, tag, dict(self.base)
        self.tracker = TrajectoryTracker(path, **{n: self.p(f'tracking.{n}') for n in (
            'heading_kp', 'heading_ki', 'heading_kd', 'cross_track_gain', 'max_cross_track')})
        self.show_path()
        return ''

    def reverse(self):
        if self.blind:
            return self.hold(self.blind)
        # Mat tag thoang qua thi van bam duong da lap, chay cham lai. Mat lau moi dung.
        if not self.visible and self.now() - self.tag_seen > self.p('lost_timeout'):
            return self.fail('mất tag')
        if self.now() - self.since > self.p('dock_timeout'):
            return self.fail('lùi quá lâu')
        old = self.planned_tag
        tag = self.tag.pose if self.tag.ready else old
        moved = hypot(self.base['x'] - self.planned_at['x'], self.base['y'] - self.planned_at['y'])
        remaining = self.path.length - self.along()
        # Lai gan, tag doc chinh xac hon: neu dich doi thi noi lai duong bac 5 tu cho dang dung.
        a, b = (standoff(t, self.p('dock_gap'), self.p('tail_offset')) for t in (tag, old))
        shift = hypot(a['x'] - b['x'], a['y'] - b['y'])
        if self.visible and moved > 0.10 and remaining > 0.15 and (
                shift > 0.004 or abs(wrap(a['yaw'] - b['yaw'])) > 0.01):
            self.plan()
        self.blocker = self.first_hit(swept_collision, self.path, start_distance=self.along(),
                                      room=self.foot_room, **self.limits(0.0))
        if self.blocker:
            return self.hold(self.where(self.blocker))
        gap, lateral, yaw = dock_error(self.base, tag, self.p('tail_offset'))
        if gap <= self.p('dock_gap') + self.p('stop_early'):
            self.drive(0.0, 0.0)
            self.turns = 0
            self.stand_still()
            return self.enter('ALIGN', f'tới nơi, lệch {lateral * 1000:+.0f} mm, '
                                       f'{degrees(yaw):+.1f}°. Đứng yên đo lại')
        try:
            # Tag vua do lech so voi luc lap duong thi doi cho dung theo do: bam duong cu, dich theo tag moi.
            here = compose(self.planned_tag, relative(tag, self.base))
            u = self.tracker.command(turned_back(here), PERIOD,
                                     max_speed=self.p('max_linear_speed'),
                                     min_speed=self.p('min_linear_speed'),
                                     max_omega=self.p('max_angular_speed'),
                                     blind=not self.visible)
        except ValueError:                  # lech qua xa duong cu: noi lai tu cho dang dung
            refused = self.plan()
            return self.fail(f'lệch khỏi đường lùi, {refused}') if refused else None
        self.drive(-u.speed, u.omega)

    # ---------- gap vat can ----------
    def must_wait(self):
        """plan() vua tu choi: dung cho vat can di khoi (True), hay bo lan thu nay de lui tu cho khac (False)?

        Da co duong trong roi moi vuong thi la vat vua toi, vd. chan nguoi: cho. Chua co duong nao thi chi cho khi
        no nam ngay truoc dock. Nam lech ra ngoai, vd. canh ban, thi lan sau lui thang tu truoc tag la tranh duoc.
        """
        if self.path is None:
            reach = self.p('footprint.half_width') + self.p('footprint.margin')
            return self.blocker is not None and in_lane(self.blocker, self.tag.pose, reach)
        # Khong lap lai duoc duong moi, vd. con qua gan dock, thi xet duong dang di do.
        self.blocker = self.first_hit(swept_collision, self.path, start_distance=self.along(),
                                      room=self.foot_room, **self.limits())
        return self.blocker is not None

    def hidden(self):
        """Chua thay tag ma sau duoi co vat dung truoc tuong: co the no dang che tag."""
        spot = before_wall(self.base, np.vstack((self.obstacles, self.low)),
                           self.p('footprint.half_length'), self.p('footprint.half_width'))
        self.blocker = None
        if spot is not None:
            low = spot - len(self.obstacles)
            self.blocker, self.seen_by = (self.obstacles[spot], 'lidar') if low < 0 else (self.low[low], 'camera')
        return self.blocker is not None

    def hold(self, why):
        self.halt()
        clear = self.p('clear_time')
        self.patience = ObstacleWait(self.now(), clear, self.p('wait_timeout'))
        self.enter('WAIT', f'{why}. Đứng yên, đường trống đủ {clear:g} giây thì lùi tiếp')

    def wait(self):
        """Dung yen cho vat can di khoi, roi lui tiep tu cho dang dung. Khong thay duong thi coi nhu con vuong."""
        self.halt()
        blocked = self.blind or (self.plan() and self.must_wait() if self.tag.ready else self.hidden())
        verdict = self.patience.look(self.now(), bool(blocked))
        if verdict == 'GIVE_UP':
            self.reason = self.blind or self.where(self.blocker)
            self.enter('FAILED', f'đã chờ {self.p("wait_timeout") / 60:g} phút, vẫn {self.reason}')
        elif verdict == 'GO' and self.path is not None:
            self.follow('Đường đã trống. ')
        elif verdict == 'GO' and self.tag.ready:
            self.enter('FACE', 'Đường đã trống. Quay đuôi thẳng vào tường rồi lập đường')
        elif verdict == 'GO':
            self.arrived()                      # vat che tag da di: tim tag lai tu dau

    def stand_still(self):
        """Dung han roi do lai tag tu dau. Bo cac anh chup luc xe con troi theo da."""
        self.halt()
        self.turning, self.good, self.settle = False, 0, self.now()
        self.tag.reset()
        self.fresh_after = self.settle + STILL

    def align(self):
        """Dung yen do lai. Trong sai so thi nhan la da dock. Ngoai sai so moi xoay cho thang roi do lai."""
        if not self.check_visible():
            return
        if self.turning:
            done = self.turn_to(self.tag.pose['yaw'], 0.15)
            if done is None:
                return self.fail(f'không cân góc được: {self.where(self.blocker)}')
            if done:
                self.stand_still()
            return
        self.halt()
        waited = self.now() - self.settle
        if not (self.measured and self.tag.ready):
            if waited > 5.0:
                self.fail('đứng trước tường mà không đo được tag')
            return
        tail, side = self.p('tail_offset'), self.p('lateral_tolerance')
        gap, lateral, yaw = dock_error(self.base, self.tag.pose, tail)
        good_gap = abs(gap - self.p('dock_gap')) <= self.p('longitudinal_tolerance')
        ok = good_gap and abs(lateral) <= side and abs(yaw) <= self.p('yaw_tolerance')
        self.good = self.good + 1 if ok else 0
        where = f'cách tường {gap * 100:.1f} cm, lệch {lateral * 1000:+.0f} mm, góc {degrees(yaw):+.1f}°'
        if self.good >= self.p('success_samples'):
            self.docked_at = dict(self.base)
            return self.enter('DOCKED', f'đuôi {where}')
        if ok or waited < STILL + 1.0:
            return
        # Xoay tai cho quanh tam xe: duoi quet ngang, con lai dung do lech cua tam xe.
        straight = lateral + tail * sin(yaw)
        if good_gap and abs(straight) <= side and self.turns < 3:
            self.turns, self.turning = self.turns + 1, True
            return self.warn(f'{where}: ngoài sai số, xoay cho thẳng')
        self.fail(f'dừng lệch: {where}')

    # ---------- phu ----------
    def remember_tag(self):
        """Ghi lai vi tri tag tren map de lan thu sau Nav2 toi dung cho hon."""
        try:
            t = self.buffer.lookup_transform('map', 'odom', Time())
        except tf2_ros.TransformException:
            return
        d = t.transform.translation
        self.known_tag_map = compose({'x': d.x, 'y': d.y, 'yaw': yaw_of(t.transform.rotation)},
                                     self.tag.pose)

    def show_path(self):
        msg = Path()
        msg.header.frame_id, msg.header.stamp = 'odom', self.get_clock().now().to_msg()
        for x, y in self.path.xy[::4]:
            pose = PoseStamped()
            pose.header = msg.header
            pose.pose.position.x, pose.pose.position.y = float(x), float(y)
            msg.poses.append(pose)
        self.path_pub.publish(msg)


def main():
    rclpy.init()
    node = DockNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    finally:
        if rclpy.ok():
            node.halt()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
