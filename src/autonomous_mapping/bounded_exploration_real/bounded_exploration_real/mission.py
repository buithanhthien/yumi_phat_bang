"""Physical Yumi exploration mission with a start-pose-centred ROI.

The frontier package selects goals using /bounded_exploration/map. Nav2 sees
the live SLAM map and a keepout mask on both costmaps. The real variant also
checks the merged LiDAR and velocity arbiter before allowing navigation.
"""

import json
import math
import os
import re
from pathlib import Path
import subprocess
import time
import uuid

import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import (DurabilityPolicy, QoSProfile, ReliabilityPolicy,
                       qos_profile_sensor_data)
from rclpy.time import Time
from action_msgs.msg import GoalStatus, GoalStatusArray
from frontier_exploration_ros2.srv import ControlExploration, StartMission
from geometry_msgs.msg import Point, PoseStamped
from nav2_msgs.action import NavigateToPose
from nav2_msgs.msg import CostmapFilterInfo
from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import LaserScan, PointCloud2
from std_msgs.msg import Bool, Empty, String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker

from .geometry import (bounded_map_data, inside_rectangle, keepout_mask,
                       observation_grid, occupancy_at, rectangle_corners)
from .nav_config import GOAL_XY_TOLERANCE, GOAL_YAW_TOLERANCE


LATCHED = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                     durability=DurabilityPolicy.TRANSIENT_LOCAL)


class ExplorationMission(Node):
    def __init__(self):
        super().__init__('bounded_exploration_mission')
        self.declare_parameter('auto_save', True)
        self.declare_parameter('use_camera', False)
        self.camera_at = 0.0
        self.camera_healthy = False
        self.return_generation = 0
        self.pending_home = None
        self.pending_observation = None
        self.drain_results = []
        self.observation_timed_out = False
        self.cloud_at = 0.
        self.stop_started_at = 0.0
        self.paused_phase = 'exploring'
        self.declare_parameter('half_width_m', 5.0)
        self.declare_parameter('half_length_m', 5.0)
        # Yumi footprint 1.04 x 0.88 m: sqrt(0.52^2 + 0.44^2) = 0.681 m.
        self.declare_parameter('footprint_circumradius_m', 0.681)
        self.declare_parameter('footprint_margin_m', 0.80)
        self.declare_parameter('map_output_dir', '/tmp/bounded_exploration_maps')
        self.declare_parameter('map_stale_seconds', 8.0)
        self.declare_parameter('mission_timeout_seconds', 1800.0)
        self.declare_parameter('idle_frontier_timeout_seconds', 45.0)
        self.declare_parameter('return_timeout_seconds', 180.0)
        self.declare_parameter('observation_points_enabled', True)
        self.declare_parameter('observation_spacing_m', 2.0)
        self.declare_parameter('observation_inset_m', 0.60)
        self.declare_parameter('observation_visited_radius_m', 1.0)
        self.declare_parameter('observation_max_points', 6)
        self.declare_parameter('observation_goal_timeout_seconds', 60.0)
        self.half_x = float(self.get_parameter('half_length_m').value)
        self.half_y = float(self.get_parameter('half_width_m').value)
        self.margin = float(self.get_parameter('footprint_margin_m').value)
        radius = float(self.get_parameter('footprint_circumradius_m').value)
        if not all(math.isfinite(v) for v in (self.half_x, self.half_y, self.margin, radius)) or (
                radius <= 0 or self.margin < radius or min(self.half_x, self.half_y) <= self.margin):
            raise ValueError('Rectangle or footprint margin is invalid')
        observation_radius = float(self.get_parameter('observation_visited_radius_m').value)
        observation_timeout = float(self.get_parameter('observation_goal_timeout_seconds').value)
        if (not all(math.isfinite(v) and v > 0 for v in (
                observation_radius, observation_timeout)) or
                int(self.get_parameter('observation_max_points').value) < 0):
            raise ValueError('Observation mission parameters are invalid')

        self.phase = 'idle'
        self.detail = ''
        self.mission_id = None
        self.start_request_id = ''
        self.accepted_starts = {}
        self.home = None
        self.center = None
        self.map = None
        self.map_at = 0.0
        self.global_costmap_at = 0.0
        self.local_costmap_at = 0.0
        self.global_costmap = None
        self.mask = None
        self.info = None
        self.start_future = None
        self.stop_future = None
        self.stop_last_at = 0.0
        self.keepout_missing_at = None
        self.keepout_ready_at = None
        self.stop_reason = ''
        self.partial_reason = ''
        self.return_goal = None
        self.return_attempts = 0
        self.return_started_at = 0.0
        self.return_retry_at = 0.0
        self.return_error = ''
        self.saver = None
        self.save_base = None
        self.save_started_at = 0.0
        self.return_succeeded = False
        self.max_local_x = 0.0
        self.max_local_y = 0.0
        self.started_at = 0.0
        self.last_goal_at = 0.0
        self.nav_goal_active = False
        self.observed_path = []
        self.observation_remaining = []
        self.observation_goal = None
        self.observation_target = None
        self.observation_started_at = 0.0
        self.observation_generation = 0
        self.observation_done = 0
        self.observation_failed = 0
        self.tf = Buffer()
        self.listener = TransformListener(self.tf, self)
        self.pose_error = ''
        self.pose_error_logged_at = 0.0
        self.pose_error_logged = ''
        self.scan_at = 0.0
        self.arbiter_at = 0.0
        self.arbiter_state = None

        self.map_pub = self.create_publisher(OccupancyGrid, '/bounded_exploration/map', LATCHED)
        self.mask_pub = self.create_publisher(OccupancyGrid, '/bounded_exploration/keepout_mask', LATCHED)
        self.info_pub = self.create_publisher(CostmapFilterInfo, '/bounded_exploration/filter_info', LATCHED)
        self.marker_pub = self.create_publisher(Marker, '/bounded_exploration/boundary', QoSProfile(
            depth=10, reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL))
        # Every Nav2 goal this mission sends (observation/return), for RViz.
        self.goal_pub = self.create_publisher(PoseStamped, '/bounded_exploration/mission_goal', 10)
        self.status_pub = self.create_publisher(String, '/bounded_exploration/status', LATCHED)
        self.estop_pub = self.create_publisher(Bool, '/velocity_arbiter/emergency_stop', 1)
        self.hold_pub = self.create_publisher(Bool, '/velocity_arbiter/mapping_hold', 1)
        self.create_subscription(OccupancyGrid, '/map', self.on_map, LATCHED)
        self.create_subscription(LaserScan, '/merged', self.on_scan,
                                 qos_profile_sensor_data)
        self.create_subscription(String, '/velocity_arbiter/state',
                                 self.on_arbiter_state, 10)
        self.create_subscription(OccupancyGrid, '/global_costmap/costmap',
                                 lambda msg: self.note_costmap('global', msg), 10)
        self.create_subscription(OccupancyGrid, '/local_costmap/costmap',
                                 lambda msg: self.note_costmap('local', msg), 10)
        self.create_subscription(Empty, '/exploration_complete', self.on_exploration_complete, LATCHED)
        self.create_subscription(PoseStamped, '/explore/selected_frontier',
                                 self.on_selected_goal, 10)
        self.create_subscription(GoalStatusArray, '/navigate_to_pose/_action/status',
                                 self.on_nav_status, LATCHED)
        self.create_subscription(PointCloud2, '/camera/camera/depth/color/points', self.on_cloud, qos_profile_sensor_data)
        self.create_subscription(String, '/auto_mapping/depth_status', self.on_camera, 10)
        for action, callback in (('pause',self.on_pause),('resume',self.on_resume),('finish',self.on_finish)):
            self.create_service(Trigger, '/bounded_exploration/'+action, callback)
        self.create_service(Trigger, '/bounded_exploration/start', self.on_start)
        self.create_service(StartMission, '/bounded_exploration/start_session', self.on_start_session)
        self.create_service(Trigger, '/bounded_exploration/cancel', self.on_cancel)
        self.create_service(Trigger, '/bounded_exploration/get_status', self.on_get_status)
        self.control_client = self.create_client(ControlExploration, '/control_exploration')
        self.nav_client = ActionClient(self, NavigateToPose, '/navigate_to_pose')
        self.create_timer(0.25, self.tick)
        self.report('idle')

    def report(self, phase, detail=''):
        self.phase, self.detail = phase, detail
        status = String()
        status.data = json.dumps({'mission_id': self.mission_id, 'start_request_id': self.start_request_id, 'state': phase,
                                  'detail': detail, 'returned_home': self.return_succeeded,
                                  'max_local_x_m': round(self.max_local_x, 3),
                                  'max_local_y_m': round(self.max_local_y, 3),
                                  'observation_points_done': self.observation_done,
                                  'observation_points_failed': self.observation_failed,
                                  'map_path': str(self.save_base) if self.save_base else ''})
        self.status_pub.publish(status)
        self.get_logger().info(status.data)

    def on_get_status(self, _request, response):
        response.success = True
        ready, reason = self.start_readiness()
        response.message = json.dumps({'start_ready': ready, 'start_wait_reason': reason, 'mission_id': self.mission_id, 'start_request_id': self.start_request_id, 'state': self.phase,
                                       'detail': self.detail, 'returned_home': self.return_succeeded,
                                       'max_local_x_m': round(self.max_local_x, 3),
                                       'max_local_y_m': round(self.max_local_y, 3),
                                       'observation_points_done': self.observation_done,
                                       'observation_points_failed': self.observation_failed,
                                       'map_path': str(self.save_base) if self.save_base else ''})
        return response

    def current_pose(self):
        try:
            transform = self.tf.lookup_transform('map', 'base_link', Time())
        except TransformException as exc:
            self.note_pose_error(f'TF map -> base_link lookup failed: {type(exc).__name__}: {exc}')
            return None
        stamp = transform.header.stamp
        age = (self.get_clock().now().nanoseconds -
               (stamp.sec * 1_000_000_000 + stamp.nanosec)) / 1e9
        if age < -0.2 or age > 1.0:
            self.note_pose_error(
                f'TF map -> base_link timestamp invalid: age={age:.6f}s, '
                f'stamp={stamp.sec}.{stamp.nanosec:09d}, allowed=[-0.2, 1.0]s')
            return None
        self.pose_error = ''
        p = PoseStamped()
        p.header = transform.header
        p.pose.position.x = transform.transform.translation.x
        p.pose.position.y = transform.transform.translation.y
        p.pose.orientation = transform.transform.rotation
        q = p.pose.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        if not all(math.isfinite(v) for v in (p.pose.position.x, p.pose.position.y, yaw)):
            self.note_pose_error('TF map -> base_link contains non-finite position or yaw')
            return None
        return p, yaw

    def note_pose_error(self, reason):
        self.pose_error = reason
        now = time.monotonic()
        # Limit console output even when the numeric timestamp changes each tick.
        if now - self.pose_error_logged_at >= 2.0 or not self.pose_error_logged:
            self.get_logger().warning(reason)
            self.pose_error_logged_at = now
            self.pose_error_logged = reason

    def start_readiness(self):
        if self.map is None or time.monotonic() - self.map_at > float(
                self.get_parameter('map_stale_seconds').value):
            return False, 'Chờ bản đồ SLAM mới'
        if self.current_pose() is None:
            return False, 'Chờ TF map → base_link'
        if not self.control_client.service_is_ready():
            return False, 'Chờ service điều khiển explorer'
        if not self.nav_client.server_is_ready():
            return False, 'Chờ action server Nav2'
        if time.monotonic() - self.scan_at > 2:
            return False, 'Chờ LiDAR ghép'
        if self.arbiter_state is None or time.monotonic() - self.arbiter_at > 2:
            return False, 'Chờ trạng thái velocity arbiter'
        if not self.arbiter_state.get('healthy', False):
            return False, 'Velocity arbiter chưa sẵn sàng'
        if self.arbiter_state.get('emergency_stop', False):
            return False, 'E-stop phần mềm đang khóa'
        if self.get_parameter('use_camera').value and (
                not self.camera_healthy or time.monotonic() - self.camera_at > 1 or
                time.monotonic() - self.cloud_at > 1):
            return False, 'Chờ depth/point cloud D435i'
        return True, ''

    def on_start_session(self, request, response):
        request_id = request.request_id
        if not re.fullmatch(r'[A-Za-z0-9_-]{1,128}', request_id):
            response.message = 'request_id không hợp lệ'
            return response
        if request_id in self.accepted_starts:
            response.accepted = True
            response.mission_id = self.accepted_starts[request_id]
            response.state = self.phase
            response.message = 'Yêu cầu đã được thực hiện'
            self.get_logger().info(f'START duplicate request_id={request_id} mission_id={response.mission_id}')
            return response
        ready, reason = self.start_readiness()
        if not ready:
            response.state = self.phase
            response.message = reason
            return response
        result = self.on_start(request, Trigger.Response())
        response.accepted = result.success
        response.state = self.phase
        response.message = result.message
        if result.success:
            response.mission_id = self.mission_id
            self.accepted_starts[request_id] = self.mission_id
            self.get_logger().info(f'START accepted request_id={request_id} mission_id={self.mission_id}')
        return response

    def on_start(self, _request, response):
        if self.phase not in ('idle', 'completed', 'return_failed', 'failed', 'cancelled'):
            response.message = 'A mission is already active'
            return response
        if self.map is None or time.monotonic() - self.map_at > float(
                self.get_parameter('map_stale_seconds').value):
            response.message = 'SLAM map is not fresh'
            return response
        pose = self.current_pose()
        if pose is None:
            response.message = 'map -> base_link TF is unavailable or stale'
            return response
        if not self.control_client.service_is_ready() or not self.nav_client.server_is_ready():
            response.message = 'Explorer or Nav2 is not ready'
            return response
        self.start_request_id = getattr(_request, 'request_id', '')
        self.mission_id = uuid.uuid4().hex
        self.home, yaw = pose
        self.center = (self.home.pose.position.x, self.home.pose.position.y, yaw)
        self.return_succeeded = False
        self.max_local_x = 0.0
        self.max_local_y = 0.0
        self.save_base = None
        self.stop_reason = ''
        self.partial_reason = ''
        self.start_future = None
        self.stop_future = None
        self.started_at = time.monotonic()
        self.last_goal_at = self.started_at
        self.nav_goal_active = False
        self.observed_path = [(self.home.pose.position.x, self.home.pose.position.y)]
        self.observation_remaining = []
        self.observation_goal = None
        self.observation_target = None
        self.observation_generation += 1
        self.observation_done = 0
        self.observation_failed = 0
        self.return_goal = None
        self.return_attempts = 0
        self.return_started_at = 0.0
        self.return_retry_at = 0.0
        self.return_error = ''
        self.build_boundary()
        self.publish_observation_markers()
        self.publish_bounded_map()
        self.report('arming', 'Waiting for both Nav2 costmap filters')
        response.success = True
        response.message = self.mission_id
        return response

    def on_cloud(self, msg):
        age = (self.get_clock().now().nanoseconds - Time.from_msg(msg.header.stamp).nanoseconds) / 1e9
        if msg.width * msg.height and -.2 <= age <= 1.0 and self.tf.can_transform(
                'base_link', msg.header.frame_id, Time.from_msg(msg.header.stamp)):
            self.cloud_at = time.monotonic()

    def on_camera(self, msg):
        try:
            self.camera_healthy = json.loads(msg.data).get('healthy') is True
            self.camera_at = time.monotonic()
        except (ValueError, TypeError, AttributeError):
            self.camera_healthy = False

    def stop_navigation(self):
        self.return_generation += 1
        if self.return_goal is not None:
            self.return_goal.cancel_goal_async()
        if self.observation_goal is not None:
            self.observation_goal.cancel_goal_async()
        self.observation_generation += 1
        self.stop_started_at = time.monotonic()

    def on_pause(self, request, response):
        if self.phase not in ('exploring','observing'):
            response.message = 'Chỉ tạm dừng khi đang khám phá hoặc quan sát'
            return response
        self.paused_phase = self.phase
        if self.observation_target:
            self.observation_remaining.insert(0,self.observation_target)
        self.stop_navigation()
        self.stop_reason = 'paused'
        self.report('stopping','Đang tạm dừng')
        response.success = True
        return response

    def on_resume(self, request, response):
        if self.phase != 'paused':
            response.message = 'Phiên chưa tạm dừng'
            return response
        healthy, reason = self.guard_healthy()
        if not healthy:
            response.message = reason
            return response
        if self.paused_phase == 'observing':
            self.observation_goal = self.observation_target = None
            self.report('observing')
            self.send_next_observation()
        else:
            self.start_future = None
            self.report('arming')
        response.success = True
        return response

    def on_finish(self, request, response):
        if self.phase not in ('arming','exploring','observing','paused'):
            response.message = 'Phiên không thể quay về lúc này'
            return response
        healthy, reason = self.guard_healthy()
        if not healthy:
            response.message = reason
            return response
        self.stop_navigation()
        self.stop_reason = 'finish'
        self.report('stopping','Kết thúc quét và quay về')
        response.success = True
        return response

    def on_cancel(self, _request, response):
        if self.phase not in ('arming', 'exploring', 'observing', 'paused', 'stopping', 'returning'):
            response.message = 'No active mission to cancel'
            return response
        if self.return_goal is not None:
            self.return_goal.cancel_goal_async()
        if self.observation_goal is not None:
            self.observation_goal.cancel_goal_async()
        self.observation_generation += 1
        self.stop_navigation()
        self.stop_reason = 'cancelled'
        self.report('stopping', 'Operator cancelled')
        response.success = True
        response.message = self.mission_id or ''
        return response

    def note_costmap(self, name, msg):
        if name == 'global':
            self.global_costmap_at = time.monotonic()
            self.global_costmap = msg
        else:
            self.local_costmap_at = time.monotonic()

    def on_scan(self, msg):
        age = (self.get_clock().now().nanoseconds - Time.from_msg(msg.header.stamp).nanoseconds) / 1e9
        if msg.header.frame_id and -.2 <= age <= 1.0 and any(
                math.isfinite(v) and msg.range_min <= v <= msg.range_max for v in msg.ranges):
            self.scan_at = time.monotonic()

    def on_arbiter_state(self, msg):
        try:
            state = json.loads(msg.data)
        except (ValueError, TypeError):
            return
        if isinstance(state, dict):
            self.arbiter_state = state
            self.arbiter_at = time.monotonic()

    def on_map(self, msg):
        if msg.header.frame_id != 'map' or not msg.data:
            return
        self.map, self.map_at = msg, time.monotonic()
        if self.center is not None and self.phase in (
                'arming', 'exploring', 'observing', 'stopping', 'returning'):
            self.publish_bounded_map()

    def publish_bounded_map(self):
        if self.map is None or self.center is None:
            return
        msg = OccupancyGrid()
        msg.header = self.map.header
        msg.info = self.map.info
        q = msg.info.origin.orientation
        origin_yaw = math.atan2(2 * (q.w * q.z + q.x * q.y),
                                1 - 2 * (q.y * q.y + q.z * q.z))
        msg.data = bounded_map_data(
            self.map.data, msg.info.width, msg.info.height, msg.info.resolution,
            msg.info.origin.position.x, msg.info.origin.position.y, origin_yaw,
            *self.center, self.half_x - self.margin, self.half_y - self.margin)
        self.map_pub.publish(msg)

    def build_boundary(self):
        x, y, yaw = self.center
        ox, oy, width, height, data = keepout_mask(
            x, y, yaw, self.half_x - self.margin, self.half_y - self.margin)
        mask = OccupancyGrid()
        mask.header.frame_id = 'map'
        mask.info.resolution = 0.10
        mask.info.width, mask.info.height = width, height
        mask.info.origin.position.x, mask.info.origin.position.y = ox, oy
        mask.info.origin.orientation.w = 1.0
        mask.data = data
        self.mask = mask
        info = CostmapFilterInfo()
        info.header.frame_id = 'map'
        info.type = 0
        info.filter_mask_topic = '/bounded_exploration/keepout_mask'
        info.base, info.multiplier = 0.0, 1.0
        self.info = info
        self.publish_boundary()

    def publish_boundary(self):
        if self.mask is None:
            return
        stamp = self.get_clock().now().to_msg()
        self.mask.header.stamp = stamp
        self.info.header.stamp = stamp
        self.mask_pub.publish(self.mask)
        self.info_pub.publish(self.info)
        for marker_id, half_x, half_y, color in (
                (0, self.half_x, self.half_y, (0.1, 0.7, 1.0)),
                (1, self.half_x - self.margin, self.half_y - self.margin, (1.0, 0.6, 0.1))):
            marker = Marker()
            marker.header.frame_id = 'map'
            marker.header.stamp = stamp
            marker.ns = 'bounded_exploration'
            marker.id = marker_id
            marker.type = Marker.LINE_STRIP
            marker.action = Marker.ADD
            marker.pose.orientation.w = 1.0
            marker.scale.x = 0.05
            marker.color.r, marker.color.g, marker.color.b = color
            marker.color.a = 1.0
            corners = rectangle_corners(*self.center, half_x, half_y)
            marker.points = [Point(x=x, y=y, z=0.08) for x, y in corners + corners[:1]]
            self.marker_pub.publish(marker)

    def publish_observation_markers(self):
        stamp = self.get_clock().now().to_msg()
        points = Marker()
        points.header.frame_id = 'map'
        points.header.stamp = stamp
        points.ns = 'bounded_observation'
        points.id = 0
        points.action = Marker.ADD if self.observation_remaining else Marker.DELETE
        points.type = Marker.SPHERE_LIST
        points.pose.orientation.w = 1.0
        points.scale.x = points.scale.y = points.scale.z = 0.17
        points.color.r, points.color.g, points.color.b, points.color.a = 0.8, 0.2, 0.8, 0.9
        points.points = [Point(x=x, y=y, z=0.14)
                         for x, y in self.observation_remaining]
        self.marker_pub.publish(points)

        target = Marker()
        target.header.frame_id = 'map'
        target.header.stamp = stamp
        target.ns = 'bounded_observation'
        target.id = 1
        target.action = Marker.ADD if self.observation_target else Marker.DELETE
        target.type = Marker.SPHERE
        target.pose.orientation.w = 1.0
        target.scale.x = target.scale.y = target.scale.z = 0.28
        target.color.r, target.color.g, target.color.b, target.color.a = 0.1, 1.0, 0.2, 0.9
        if self.observation_target:
            target.pose.position.x, target.pose.position.y = self.observation_target
            target.pose.position.z = 0.18
        self.marker_pub.publish(target)

    def on_selected_goal(self, msg):
        if self.phase != 'exploring' or self.center is None:
            return
        self.last_goal_at = time.monotonic()
        if not inside_rectangle(msg.pose.position.x, msg.pose.position.y, *self.center,
                                self.half_x - self.margin, self.half_y - self.margin):
            self.get_logger().error('Explorer selected a goal outside safe ROI')
            self.stop_reason = 'failed'
            self.report('stopping', 'Explorer selected a goal outside safe ROI')

    def on_nav_status(self, msg):
        was_active = self.nav_goal_active
        self.nav_goal_active = any(item.status in (
            GoalStatus.STATUS_ACCEPTED, GoalStatus.STATUS_EXECUTING,
            GoalStatus.STATUS_CANCELING) for item in msg.status_list)
        if self.phase == 'exploring' and (was_active or self.nav_goal_active):
            # Idle time starts when an active goal ends, not when it was selected.
            self.last_goal_at = time.monotonic()

    def on_exploration_complete(self, _msg):
        if self.phase == 'exploring':
            self.stop_reason = 'complete'
            self.report('stopping', 'No frontier found inside bounded map')

    def guard_healthy(self):
        now = time.monotonic()
        if self.get_parameter('use_camera').value and (
                not self.camera_healthy or now - self.camera_at > 1.0 or now - self.cloud_at > 1.0):
            return False, 'Camera depth unavailable or stale'
        if now - self.scan_at > 2.0:
            return False, 'Merged LiDAR /merged is unavailable or stale'
        if now - self.arbiter_at > 2.0 or self.arbiter_state is None:
            return False, 'Velocity arbiter state is unavailable or stale'
        if not self.arbiter_state.get('healthy', False):
            return False, 'Velocity arbiter reports unhealthy output'
        if not self.arbiter_state.get('mapping_hold_armed', False):
            return False, 'Velocity arbiter mapping hold is not acknowledged; restart the mapping stack'
        if self.arbiter_state.get('emergency_stop', False):
            return False, 'Velocity arbiter emergency stop is active'
        if self.mask is None or self.info is None:
            return False, 'Missing ROI mask'
        now = time.monotonic()
        if now - self.global_costmap_at > 5 or now - self.local_costmap_at > 5:
            return False, 'Nav2 costmap is unavailable or stale'
        if now - self.map_at > float(self.get_parameter('map_stale_seconds').value):
            return False, 'SLAM map is stale'
        pose = self.current_pose()
        if pose is None:
            return False, 'Robot pose is unavailable or stale: ' + self.pose_error
        dx = pose[0].pose.position.x - self.center[0]
        dy = pose[0].pose.position.y - self.center[1]
        c, s = math.cos(self.center[2]), math.sin(self.center[2])
        self.max_local_x = max(self.max_local_x, abs(c * dx + s * dy))
        self.max_local_y = max(self.max_local_y, abs(-s * dx + c * dy))
        if not self.observed_path or math.hypot(
                pose[0].pose.position.x - self.observed_path[-1][0],
                pose[0].pose.position.y - self.observed_path[-1][1]) >= 0.25:
            self.observed_path.append((pose[0].pose.position.x,
                                       pose[0].pose.position.y))
        if not inside_rectangle(pose[0].pose.position.x, pose[0].pose.position.y,
                                *self.center, self.half_x - self.margin,
                                self.half_y - self.margin):
            return False, 'Robot center reached or crossed safe ROI boundary'
        return self.keepout_health(now)

    def keepout_health(self, now):
        if (self.keepout_missing_at is not None and
                now - self.keepout_missing_at >= 3.0 and
                self.phase in ('exploring', 'observing', 'returning')):
            return False, 'Keepout reconnection timed out after 3s'
        subscribed = (self.info_pub.get_subscription_count() >= 2 and
                      self.mask_pub.get_subscription_count() >= 2)
        if not subscribed:
            if self.keepout_missing_at is None:
                self.keepout_missing_at = now
                self.get_logger().warning('KEEPOUT_WAIT: holding motion; waiting up to 3s for filter subscriptions')
            self.keepout_ready_at = None
        elif self.keepout_missing_at is not None:
            if self.keepout_ready_at is None:
                self.keepout_ready_at = now
            if now - self.keepout_ready_at >= 0.5:
                self.get_logger().info('KEEPOUT_READY: subscriptions stable; motion hold may release')
                self.keepout_missing_at = self.keepout_ready_at = None
        if self.keepout_missing_at is not None:
            if now - self.keepout_missing_at >= 3.0:
                return False, 'Keepout reconnection timed out after 3s'
            return False, 'Keepout reconnecting'
        return True, ''

    def request_explorer(self, action):
        request = ControlExploration.Request()
        request.action = action
        request.delay_seconds = 0.0
        request.quit_after_stop = False
        return self.control_client.call_async(request)

    def tick(self):
        # Until an active phase passes all guards, keep hardware output at zero.
        if self.phase not in ('exploring', 'observing', 'returning'):
            self.hold_pub.publish(Bool(data=True))
        if self.phase == 'arming':
            healthy, reason = self.guard_healthy()
            if not healthy:
                if self.detail != reason:
                    self.report('arming', reason)
                return
            if self.start_future is None:
                self.start_future = self.request_explorer(ControlExploration.Request.ACTION_START)
            elif self.start_future.done():
                result = self.start_future.result()
                self.start_future = None
                if result and result.accepted:
                    self.last_goal_at = time.monotonic()
                    self.report('exploring')
                else:
                    self.report('failed', 'Explorer did not accept start')
        elif self.phase in ('exploring', 'observing', 'returning'):
            healthy, reason = self.guard_healthy()
            self.hold_pub.publish(Bool(data=not healthy))
            if not healthy and reason == 'Keepout reconnecting':
                return
            if not healthy:
                self.estop_pub.publish(Bool(data=True))
                self.stop_navigation()
                self.stop_reason = 'failed'
                self.report('stopping', reason)
                # Request stop in this callback, before the next 250 ms tick.
                # The stop handshake still verifies IDLE and drains active goals.
                self.tick_stopping()
            elif self.phase == 'exploring':
                now = time.monotonic()
                if now - self.started_at > float(self.get_parameter('mission_timeout_seconds').value):
                    self.stop_reason = 'partial'
                    self.partial_reason = 'Mission time limit reached'
                    self.report('stopping', self.partial_reason)
                elif (not self.nav_goal_active and
                      now - self.last_goal_at > float(
                          self.get_parameter('idle_frontier_timeout_seconds').value)):
                    self.stop_reason = 'partial'
                    self.partial_reason = 'No reachable frontier was selected before idle timeout'
                    self.report('stopping', self.partial_reason)
            elif self.phase == 'observing':
                if self.observation_target is not None and time.monotonic() - (
                        self.observation_started_at) > float(self.get_parameter(
                            'observation_goal_timeout_seconds').value):
                    if self.observation_goal is not None:
                        self.observation_goal.cancel_goal_async()
                    self.observation_timed_out = True
                    if time.monotonic()-self.observation_started_at > float(self.get_parameter(
                            'observation_goal_timeout_seconds').value)+10:
                        self.estop_pub.publish(Bool(data=True))
                        self.stop_navigation()
                        self.stop_reason='failed'
                        self.report('stopping','Không xác nhận được dừng điểm quan sát')
            elif self.phase == 'returning':
                if time.monotonic() - self.return_started_at > float(
                        self.get_parameter('return_timeout_seconds').value):
                    if self.return_goal is not None:
                        self.return_goal.cancel_goal_async()
                    self.estop_pub.publish(Bool(data=True))
                    self.stop_navigation()
                    self.return_error = 'Return time limit reached'
                    self.report('return_failed', self.return_error)
                    self.begin_save()
                elif self.return_retry_at and time.monotonic() >= self.return_retry_at:
                    self.return_retry_at = 0.0
                    self.begin_return()
        elif self.phase == 'stopping':
            self.tick_stopping()
        elif self.phase == 'saving':
            self.tick_saving()

    def tick_stopping(self):
        if not self.control_client.service_is_ready():
            self.estop_pub.publish(Bool(data=True))
            self.report('failed', 'Explorer control service disappeared during stop')
            return
        now = time.monotonic()
        if not self.stop_started_at:
            self.stop_started_at = now
        if now - self.stop_started_at > 30:
            self.estop_pub.publish(Bool(data=True))
            self.report('failed','Không xác nhận được dừng điều hướng')
            return
        if self.stop_future is not None:
            if not self.stop_future.done():
                return
            result = self.stop_future.result()
            self.stop_future = None
            if result and result.state == ControlExploration.Request.STATE_IDLE and not self.nav_goal_active and self.pending_home is None and self.pending_observation is None and all(f.done() for f in self.drain_results):
                self.stop_started_at = 0.
                self.drain_results.clear()
                if self.stop_reason == 'paused':
                    self.report('paused')
                elif self.stop_reason == 'finish':
                    self.begin_return()
                elif self.stop_reason == 'cancelled':
                    self.report('cancelled')
                elif self.stop_reason == 'complete':
                    self.begin_observations()
                elif self.stop_reason == 'partial':
                    self.begin_return()
                else:
                    self.report('failed', self.detail)
                return
        if now - self.stop_last_at > 0.5:
            self.stop_future = self.request_explorer(ControlExploration.Request.ACTION_STOP)
            self.stop_last_at = now

    @staticmethod
    def grid_cost(grid, x, y):
        q = grid.info.origin.orientation
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y),
                         1 - 2 * (q.y * q.y + q.z * q.z))
        return occupancy_at(grid.data, grid.info.width, grid.info.height,
                            grid.info.resolution, grid.info.origin.position.x,
                            grid.info.origin.position.y, yaw, x, y)

    def observation_point_valid(self, x, y):
        if self.map is None or self.global_costmap is None or (
                self.map.header.frame_id != 'map' or
                self.global_costmap.header.frame_id != 'map'):
            return False
        map_value = self.grid_cost(self.map, x, y)
        cost = self.grid_cost(self.global_costmap, x, y)
        return (map_value is not None and 0 <= map_value <= 20 and
                cost is not None and 0 <= cost <= 30)

    def begin_observations(self):
        if not bool(self.get_parameter('observation_points_enabled').value):
            self.begin_return()
            return
        try:
            points = observation_grid(
                *self.center, self.half_x - self.margin, self.half_y - self.margin,
                float(self.get_parameter('observation_spacing_m').value),
                float(self.get_parameter('observation_inset_m').value))
        except ValueError as exc:
            self.stop_reason = 'partial'
            self.partial_reason = str(exc)
            self.get_logger().error(str(exc))
            self.begin_return()
            return
        self.observation_remaining = [point for point in points
                                      if self.observation_point_valid(*point)]
        self.publish_observation_markers()
        self.report('observing', 'Checking additional observation points')
        self.send_next_observation()

    def send_next_observation(self):
        if self.phase != 'observing':
            return
        if not self.nav_client.server_is_ready():
            self.observation_failed += 1
            self.finish_observations()
            return
        pose = self.current_pose()
        if pose is None:
            self.observation_failed += 1
            self.finish_observations()
            return
        x0, y0 = pose[0].pose.position.x, pose[0].pose.position.y
        radius = float(self.get_parameter('observation_visited_radius_m').value)
        self.observation_remaining.sort(key=lambda point: math.hypot(
            point[0] - x0, point[1] - y0))
        limit = max(0, int(self.get_parameter('observation_max_points').value))
        while self.observation_remaining and self.observation_done + self.observation_failed < limit:
            x, y = self.observation_remaining.pop(0)
            if not self.observation_point_valid(x, y) or any(
                    math.hypot(x - px, y - py) < radius
                    for px, py in self.observed_path):
                continue
            goal = NavigateToPose.Goal()
            goal.pose.header.frame_id = 'map'
            goal.pose.header.stamp = self.get_clock().now().to_msg()
            goal.pose.pose.position.x = x
            goal.pose.pose.position.y = y
            goal.pose.pose.orientation = pose[0].pose.orientation
            self.observation_generation += 1
            generation = self.observation_generation
            self.observation_target = (x, y)
            self.observation_started_at = time.monotonic()
            self.observation_timed_out = False
            self.publish_observation_markers()
            self.report('observing', f'Nav2 observation goal ({x:.2f}, {y:.2f})')
            self.goal_pub.publish(goal.pose)
            future = self.nav_client.send_goal_async(goal)
            self.pending_observation = future
            future.add_done_callback(
                lambda done, token=generation: self.on_observation_accepted(done, token))
            return
        self.finish_observations()

    def on_observation_accepted(self, future, generation):
        if self.pending_observation is future:
            self.pending_observation = None
        if self.phase != 'observing' or generation != self.observation_generation:
            try:
                stale_handle = future.result()
                if stale_handle.accepted:
                    self.drain_results.append(stale_handle.get_result_async())
                    stale_handle.cancel_goal_async()
            except Exception:
                self.estop_pub.publish(Bool(data=True))
            return
        try:
            handle = future.result()
            if not handle.accepted:
                raise RuntimeError('Nav2 rejected observation goal')
            self.observation_goal = handle
            result_future = handle.get_result_async()
            self.drain_results.append(result_future)
            result_future.add_done_callback(
                lambda done, token=generation: self.on_observation_result(done, token))
        except Exception as exc:
            self.get_logger().warn('Observation goal rejected: ' + str(exc))
            self.observation_target = None
            self.observation_failed += 1
            self.send_next_observation()

    def on_observation_result(self, future, generation):
        if self.phase != 'observing' or generation != self.observation_generation:
            return
        try:
            result = future.result()
            succeeded = (not self.observation_timed_out and result.status == GoalStatus.STATUS_SUCCEEDED and
                         result.result.error_code == 0)
        except Exception:
            succeeded = False
        if succeeded:
            self.observation_done += 1
        else:
            self.observation_failed += 1
        self.observation_goal = None
        self.observation_target = None
        self.send_next_observation()

    def finish_observations(self):
        self.observation_remaining = []
        self.observation_target = None
        self.publish_observation_markers()
        if self.observation_failed:
            self.stop_reason = 'partial'
            self.partial_reason = f'{self.observation_failed} observation goal(s) failed'
        self.begin_return()

    def begin_return(self):
        if self.return_started_at == 0.0:
            self.return_started_at = time.monotonic()
        if self.home is None or not self.nav_client.server_is_ready():
            self.return_failure('Nav2 unavailable for return')
            return
        goal = NavigateToPose.Goal()
        goal.pose = self.home
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        self.return_attempts += 1
        self.report('returning', 'Return attempt ' + str(self.return_attempts))
        self.goal_pub.publish(goal.pose)
        future = self.nav_client.send_goal_async(goal)
        self.return_generation += 1
        generation = self.return_generation
        self.pending_home = future
        future.add_done_callback(lambda done: self.on_return_accepted(done, generation))

    def on_return_accepted(self, future, generation):
        if self.pending_home is future:
            self.pending_home = None
        if self.phase != 'returning' or generation != self.return_generation:
            try:
                handle = future.result()
                if handle.accepted:
                    self.drain_results.append(handle.get_result_async())
                    handle.cancel_goal_async()
            except Exception:
                self.estop_pub.publish(Bool(data=True))
            return
        try:
            handle = future.result()
            if not handle.accepted:
                raise RuntimeError('Nav2 rejected home goal')
            self.return_goal = handle
            result_future = handle.get_result_async()
            self.drain_results.append(result_future)
            result_future.add_done_callback(lambda done: self.on_return_result(done, generation))
        except Exception as exc:
            self.return_failure(str(exc))

    def on_return_result(self, future, generation):
        if self.phase != 'returning' or generation != self.return_generation:
            return
        try:
            result = future.result()
            self.return_succeeded = (result.status == GoalStatus.STATUS_SUCCEEDED and
                                     result.result.error_code == 0)
        except Exception:
            self.return_succeeded = False
        if self.return_succeeded:
            pose = self.current_pose()
            if pose is None or self.home is None:
                self.return_succeeded = False
            else:
                dx = pose[0].pose.position.x - self.home.pose.position.x
                dy = pose[0].pose.position.y - self.home.pose.position.y
                home_q = self.home.pose.orientation
                home_yaw = math.atan2(2 * (home_q.w * home_q.z + home_q.x * home_q.y),
                                      1 - 2 * (home_q.y * home_q.y + home_q.z * home_q.z))
                yaw_error = math.atan2(math.sin(pose[1] - home_yaw),
                                       math.cos(pose[1] - home_yaw))
                distance = math.hypot(dx, dy)
                self.return_succeeded = (distance <= GOAL_XY_TOLERANCE and
                                         abs(yaw_error) <= GOAL_YAW_TOLERANCE)
                self.get_logger().info(
                    f'HOME_CHECK distance={distance:.4f}m yaw_error={yaw_error:.4f}rad '
                    f'limits=({GOAL_XY_TOLERANCE}m, {GOAL_YAW_TOLERANCE}rad) '
                    f'accepted={self.return_succeeded}')
        self.return_goal = None
        if not self.return_succeeded:
            self.return_failure('Nav2 did not reach the start pose')
        else:
            self.begin_save()

    def return_failure(self, reason):
        self.return_error = reason
        if self.return_attempts < 3 and time.monotonic() - self.return_started_at < float(
                self.get_parameter('return_timeout_seconds').value):
            self.return_retry_at = time.monotonic() + 1.0
            self.report('returning', reason + '; retry scheduled')
        else:
            self.report('return_failed', reason)
            self.begin_save()

    def begin_save(self):
        if not self.get_parameter('auto_save').value:
            self.report('ready_to_save' if self.return_succeeded else 'return_failed',
                        'Đã về vị trí xuất phát. Hãy đặt tên và lưu bản đồ.' if self.return_succeeded else
                        'Không về được điểm xuất phát. Robot đã dừng, có thể lưu map.')
            return
        output_dir = Path(str(self.get_parameter('map_output_dir').value)).expanduser()
        try:
            output_dir.mkdir(parents=True, exist_ok=True)
            self.save_base = output_dir / ('exploration_' + self.mission_id)
            command = ['ros2', 'run', 'nav2_map_server', 'map_saver_cli', '-f',
                       str(self.save_base), '--fmt', 'pgm', '--ros-args',
                       '-p', 'save_map_timeout:=10.0',
                       '-p', 'map_subscribe_transient_local:=true']
            self.saver = subprocess.Popen(command, env=os.environ.copy())
            self.save_started_at = time.monotonic()
            self.report('saving')
        except Exception as exc:
            self.report('failed', 'Cannot start map saver: ' + str(exc))

    def tick_saving(self):
        result = self.saver.poll()
        if result is None and time.monotonic() - self.save_started_at > 25:
            self.saver.terminate()
            self.report('failed', 'Map save timed out')
            return
        if result is None:
            return
        if result == 0 and self.save_base.with_suffix('.yaml').is_file() and (
                self.save_base.with_suffix('.pgm').is_file()):
            phase = ('return_failed' if not self.return_succeeded else
                     'partial' if self.stop_reason == 'partial' else 'completed')
            detail = ('Map saved; ' + self.return_error if phase == 'return_failed' else
                      'Map saved; ' + self.partial_reason if phase == 'partial' else
                      f'Map saved; frontier pass finished and {self.observation_done} '
                      'additional observation point(s) reached')
            self.report(phase, detail)
        else:
            self.report('failed', 'Map saver failed with exit code ' + str(result))


def main():
    rclpy.init()
    node = ExplorationMission()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
