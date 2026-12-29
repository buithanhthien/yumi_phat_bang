"""Phần ROS của cột Docking, không có Qt ở đây.

Có node và luồng riêng để ảnh camera và TF không chen vào hàng chờ của node giao diện, nhờ vậy bản đồ và đèn
trạng thái không bị trễ. Luồng này chỉ cất dữ liệu mới nhất, cột Docking tự đọc 20 lần mỗi giây.
Riêng lệnh lái tay do cột Docking gửi từ vòng lặp giao diện: giao diện treo thì hết lệnh, xe tự dừng.
"""
import json
import queue
import threading
from math import cos, sin

import rclpy
import tf2_ros
from apriltag_msgs.msg import AprilTagDetectionArray
from geometry_msgs.msg import PoseStamped, Twist
from rclpy.executors import SingleThreadedExecutor
from rclpy.qos import DurabilityPolicy, QoSProfile, qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, Image
from std_msgs.msg import String
from std_srvs.srv import Trigger

from yumi_apriltag_real.dock_geometry import yaw_of
from yumi_apriltag_real.dock_states import RESTING
from yumi_apriltag_real.settings import SMALL_IMAGE
from yumi_apriltag_real.tag_watch import TagWatch


class DockingLink:
    def __init__(self, tail, tag_half):
        node = self.node = rclpy.create_node('robot_ui_docking')
        self.buffer = tf2_ros.Buffer()
        self.listener = tf2_ros.TransformListener(self.buffer, node)
        self.watcher = TagWatch(self.buffer, tail, tag_half)
        self.image, self.image_topic = None, None
        self.news = queue.SimpleQueue()         # các bản tin /dock/status chưa đọc
        self.state = None                       # trạng thái mới nhất của dock_node
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        history = QoSProfile(depth=30, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        node.create_subscription(String, '/dock/status', self.on_status, history)
        node.create_subscription(AprilTagDetectionArray, '/detections', self.watcher.on_detections,
                                 qos_profile_sensor_data)
        node.create_subscription(CameraInfo, '/camera/camera/color/camera_info', self.watcher.on_info,
                                 qos_profile_sensor_data)
        self.start_client = node.create_client(Trigger, '/dock/start')
        self.cancel_client = node.create_client(Trigger, '/dock/cancel')
        self.start_pub = node.create_publisher(PoseStamped, '/dock/start_from', 1)
        self.predock_pub = node.create_publisher(PoseStamped, '/dock/predock', latched)     # cho RViz thật
        self.teleop = node.create_publisher(Twist, '/cmd_vel_sources/teleop', 1)
        self.executor = SingleThreadedExecutor()
        self.executor.add_node(node)
        self.closing = False
        self.thread = threading.Thread(target=self.run, name='docking_ros', daemon=True)
        self.thread.start()

    def run(self):
        while rclpy.ok() and not self.closing:
            try:
                self.executor.spin_once(timeout_sec=0.2)
            except Exception as error:          # một bản tin hỏng không được làm chết cả luồng
                if not self.closing:
                    self.node.get_logger().error(f'docking: {error}')

    def shutdown(self):
        self.closing = True
        self.executor.wake()
        self.thread.join(timeout=1.0)
        self.executor.shutdown(timeout_sec=0.5)
        self.node.destroy_node()

    # ---------- dữ liệu vào ----------
    def on_status(self, msg):
        status = json.loads(msg.data)
        self.state = status['state']
        self.news.put(status)

    def on_image(self, msg):
        self.watcher.camera_frame = msg.header.frame_id
        self.image = msg

    def watch_camera(self, wanted):
        """Chỉ nhận ảnh khi cột Docking đang mở, đóng lại thì thôi cho nhẹ máy."""
        if wanted and self.image_topic is None:
            self.image_topic = self.node.create_subscription(Image, SMALL_IMAGE[1], self.on_image,
                                                             qos_profile_sensor_data)
        elif not wanted and self.image_topic is not None:
            self.node.destroy_subscription(self.image_topic)
            self.image = self.image_topic = None

    def take_image(self):
        image, self.image = self.image, None
        return image

    @property
    def ready(self):
        """Node docking đang chạy và nhận lệnh được."""
        return self.start_client.service_is_ready()

    @property
    def amcl_ready(self):
        """AMCL đã cấu hình xong, đang chờ hoặc đã có vị trí ban đầu."""
        return self.node.count_subscribers('/initialpose') > 0

    @property
    def busy(self):
        return self.ready and self.state is not None and self.state not in RESTING

    def robot_on_map(self):
        """{x, y, yaw} của xe trên bản đồ, None khi AMCL chưa định vị."""
        try:
            t = self.buffer.lookup_transform('map', 'base_link', Time()).transform
        except tf2_ros.TransformException:
            return None
        return {'x': t.translation.x, 'y': t.translation.y, 'yaw': yaw_of(t.rotation)}

    # ---------- lệnh ra ----------
    def pose_message(self, pose):
        msg = PoseStamped()
        msg.header.frame_id = 'map'
        msg.header.stamp = self.node.get_clock().now().to_msg()
        msg.pose.position.x, msg.pose.position.y = pose['x'], pose['y']
        msg.pose.orientation.z, msg.pose.orientation.w = sin(pose['yaw'] / 2), cos(pose['yaw'] / 2)
        return msg

    def start(self, pose=None):
        """Bắt đầu docking từ pre-dock đã lưu; None thì từ pre-dock chuẩn tính theo chỗ dán tag."""
        if pose:
            self.start_pub.publish(self.pose_message(pose))
        else:
            self.start_client.call_async(Trigger.Request())

    def cancel(self):
        self.cancel_client.call_async(Trigger.Request())

    def show_predock(self, pose):
        self.predock_pub.publish(self.pose_message(pose))

    def drive(self, v, w):
        msg = Twist()
        msg.linear.x, msg.angular.z = float(v), float(w)
        self.teleop.publish(msg)
