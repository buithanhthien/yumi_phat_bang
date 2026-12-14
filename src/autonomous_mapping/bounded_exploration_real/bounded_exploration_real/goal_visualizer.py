"""RViz history of every navigation goal of an exploration session.

Frontier goals come from /explore/selected_frontier, observation and return
goals from /bounded_exploration/mission_goal. Each goal is paired with the
next new NavigateToPose goal id and coloured by its result:
yellow = running, green = reached, red = aborted, grey = cancelled.
"""

import math

import rclpy
from action_msgs.msg import GoalStatus, GoalStatusArray
from geometry_msgs.msg import Point, PoseStamped
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import ColorRGBA
from visualization_msgs.msg import Marker, MarkerArray

COLORS = {
    'pending': (0.6, 0.6, 1.0),
    GoalStatus.STATUS_ACCEPTED: (1.0, 0.85, 0.0),
    GoalStatus.STATUS_EXECUTING: (1.0, 0.85, 0.0),
    GoalStatus.STATUS_CANCELING: (0.6, 0.6, 0.6),
    GoalStatus.STATUS_SUCCEEDED: (0.1, 0.8, 0.2),
    GoalStatus.STATUS_CANCELED: (0.6, 0.6, 0.6),
    GoalStatus.STATUS_ABORTED: (0.9, 0.1, 0.1),
}
LABELS = {'frontier': 'F', 'mission': 'M'}


class GoalVisualizer(Node):
    def __init__(self):
        super().__init__('bounded_exploration_goal_visualizer')
        self.goals = []          # dicts: x, y, yaw, source, goal_id, status
        self.known_ids = set()
        latched = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                             durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub = self.create_publisher(MarkerArray, '/bounded_exploration/goal_history', latched)
        self.create_subscription(PoseStamped, '/explore/selected_frontier',
                                 lambda m: self.on_goal(m, 'frontier'), 10)
        self.create_subscription(PoseStamped, '/bounded_exploration/mission_goal',
                                 lambda m: self.on_goal(m, 'mission'), 10)
        self.create_subscription(GoalStatusArray, '/navigate_to_pose/_action/status',
                                 self.on_status, latched)
        self.create_timer(0.5, self.publish)

    def on_goal(self, msg, source):
        p, q = msg.pose.position, msg.pose.orientation
        if not all(math.isfinite(v) for v in (p.x, p.y)):
            return
        last = self.goals[-1] if self.goals else None
        # The explorer may republish the active goal; keep one entry.
        if (last and last['source'] == source and math.hypot(last['x'] - p.x, last['y'] - p.y) < 0.05
                and last['status'] in ('pending', GoalStatus.STATUS_ACCEPTED,
                                       GoalStatus.STATUS_EXECUTING)):
            return
        yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        self.goals.append({'x': p.x, 'y': p.y, 'yaw': yaw, 'source': source,
                           'goal_id': None, 'status': 'pending'})
        self.get_logger().info(
            f'Goal #{len(self.goals)} [{source}] -> ({p.x:.2f}, {p.y:.2f})')

    def on_status(self, msg):
        for item in msg.status_list:
            gid = bytes(item.goal_info.goal_id.uuid)
            if gid not in self.known_ids:
                self.known_ids.add(gid)
                for goal in reversed(self.goals):
                    if goal['goal_id'] is None:
                        goal['goal_id'] = gid
                        break
            for goal in self.goals:
                if goal['goal_id'] == gid and goal['status'] != item.status:
                    goal['status'] = item.status
                    if item.status in (GoalStatus.STATUS_SUCCEEDED, GoalStatus.STATUS_ABORTED,
                                       GoalStatus.STATUS_CANCELED):
                        name = {4: 'reached', 5: 'cancelled', 6: 'aborted'}[item.status]
                        self.get_logger().info(
                            f"Goal #{self.goals.index(goal) + 1} {name} "
                            f"({goal['x']:.2f}, {goal['y']:.2f})")

    def publish(self):
        stamp = self.get_clock().now().to_msg()
        out = MarkerArray()
        clear = Marker()
        clear.action = Marker.DELETEALL
        out.markers.append(clear)

        def marker(ns, mid, kind):
            m = Marker()
            m.header.frame_id, m.header.stamp = 'map', stamp
            m.ns, m.id, m.type, m.action = ns, mid, kind, Marker.ADD
            m.pose.orientation.w = 1.0
            return m

        path = marker('goal_order', 0, Marker.LINE_STRIP)
        path.scale.x = 0.03
        path.color = ColorRGBA(r=0.2, g=0.6, b=1.0, a=0.8)
        for index, goal in enumerate(self.goals):
            r, g, b = COLORS.get(goal['status'], (0.6, 0.6, 0.6))
            latest = index == len(self.goals) - 1
            arrow = marker('goal', index, Marker.ARROW)
            arrow.pose.position.x, arrow.pose.position.y = goal['x'], goal['y']
            arrow.pose.position.z = 0.05
            arrow.pose.orientation.z = math.sin(goal['yaw'] / 2)
            arrow.pose.orientation.w = math.cos(goal['yaw'] / 2)
            arrow.scale.x, arrow.scale.y, arrow.scale.z = (
                (0.6, 0.12, 0.12) if latest else (0.35, 0.07, 0.07))
            arrow.color = ColorRGBA(r=r, g=g, b=b, a=1.0)
            out.markers.append(arrow)
            dot = marker('goal_dot', index, Marker.SPHERE)
            dot.pose.position = Point(x=goal['x'], y=goal['y'], z=0.05)
            dot.scale.x = dot.scale.y = dot.scale.z = 0.25 if latest else 0.15
            dot.color = ColorRGBA(r=r, g=g, b=b, a=0.9)
            out.markers.append(dot)
            text = marker('goal_label', index, Marker.TEXT_VIEW_FACING)
            text.pose.position = Point(x=goal['x'], y=goal['y'], z=0.4)
            text.scale.z = 0.22
            text.color = ColorRGBA(r=1.0, g=1.0, b=1.0, a=1.0)
            text.text = f"{index + 1}{LABELS[goal['source']]}"
            out.markers.append(text)
            path.points.append(Point(x=goal['x'], y=goal['y'], z=0.03))
        if len(path.points) >= 2:
            out.markers.append(path)
        self.pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = GoalVisualizer()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
