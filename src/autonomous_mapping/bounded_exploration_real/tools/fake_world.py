"""Offline stand-in for Yumi SLAM/LiDAR (fixed pose, small room, /merged). Use only in an isolated ROS domain."""
import math
import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import LaserScan
from tf2_ros import TransformBroadcaster


class Fake(Node):
    def __init__(self):
        super().__init__('fake_yumi_world')
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                             reliability=ReliabilityPolicy.RELIABLE)
        self.map_pub = self.create_publisher(OccupancyGrid, '/map', latched)
        self.scan_pub = self.create_publisher(LaserScan, '/merged', 10)
        self.odom_pub = self.create_publisher(Odometry, '/odometry/filtered', 10)
        self.tf = TransformBroadcaster(self)
        self.create_timer(0.1, self.tick)
        self.create_timer(1.0, self.publish_map)

    def publish_map(self):
        m = OccupancyGrid()
        m.header.frame_id = 'map'
        m.header.stamp = self.get_clock().now().to_msg()
        m.info.resolution, m.info.width, m.info.height = 0.05, 200, 200
        m.info.origin.position.x = m.info.origin.position.y = -5.0
        m.info.origin.orientation.w = 1.0
        data = []
        for j in range(200):
            for i in range(200):
                x, y = -5 + i * .05, -5 + j * .05
                if abs(x) < 3 and abs(y) < 2.5:
                    data.append(100 if (abs(x) > 2.9 or abs(y) > 2.4) and x < 2.9 else 0)
                else:
                    data.append(-1)
        m.data = data
        self.map_pub.publish(m)

    def tick(self):
        now = self.get_clock().now().to_msg()
        for parent, child in (('map', 'odom'), ('odom', 'base_link')):
            t = TransformStamped()
            t.header.stamp, t.header.frame_id, t.child_frame_id = now, parent, child
            t.transform.rotation.w = 1.0
            self.tf.sendTransform(t)
        o = Odometry()
        o.header.stamp, o.header.frame_id, o.child_frame_id = now, 'odom', 'base_link'
        o.pose.pose.orientation.w = 1.0
        self.odom_pub.publish(o)
        s = LaserScan()
        s.header.stamp, s.header.frame_id = now, 'base_link'
        s.angle_min, s.angle_max, s.angle_increment = -math.pi, math.pi, math.pi / 180
        s.range_min, s.range_max = 0.1, 16.0
        s.ranges = [min(2.9 / max(abs(math.cos(a)), 1e-3), 2.4 / max(abs(math.sin(a)), 1e-3))
                    if math.cos(a) <= 0 else 16.5
                    for a in [s.angle_min + k * s.angle_increment for k in range(360)]]
        self.scan_pub.publish(s)


rclpy.init()
rclpy.spin(Fake())
