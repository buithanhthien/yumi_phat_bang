"""Check for conflicting sessions before a popup owns the robot stack."""
import time

import rclpy
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor


def check_graph():
    context = Context()
    rclpy.init(context=context)
    node = rclpy.create_node('bounded_mapping_preflight', context=context)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(node)
    try:
        deadline = time.monotonic() + 1.5
        while time.monotonic() < deadline:
            conflicts = set(node.get_node_names()) & {
                'amcl', 'map_server', 'slam_toolbox', 'controller_server',
                'bt_navigator', 'velocity_arbiter', 'bounded_exploration_mission',
                'auto_mapping_runtime', 'human_following_node', 'camera_preview_node',
            }
            if conflicts:
                raise RuntimeError(
                    'Hãy dừng phiên ROS đang sử dụng robot: ' + ', '.join(sorted(conflicts)))
            executor.spin_once(timeout_sec=.1)
    finally:
        executor.shutdown()
        node.destroy_node()
        context.shutdown()
