"""Read-only probe: why does the planner say "Start occupied"?

Prints /map, global costmap and keepout values under base_link and the number
of /merged LiDAR points that fall inside Yumi's 1.04 x 0.88 m footprint.
"""
import math
import time

import rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rclpy.time import Time
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener


def main():
    rclpy.init()
    node = rclpy.create_node('start_occupied_probe')
    latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                         reliability=ReliabilityPolicy.RELIABLE)
    grids, scans = {}, []
    for topic in ('/map', '/global_costmap/costmap', '/bounded_exploration/keepout_mask'):
        node.create_subscription(OccupancyGrid, topic,
                                 lambda m, t=topic: grids.__setitem__(t, m), latched)
    node.create_subscription(LaserScan, '/merged', scans.append, 10)
    buf = Buffer()
    TransformListener(buf, node)
    end = time.time() + 8
    while time.time() < end:
        rclpy.spin_once(node, timeout_sec=0.1)
    tf = buf.lookup_transform('map', 'base_link', Time()).transform
    rx, ry = tf.translation.x, tf.translation.y
    print(f'robot in map: ({rx:.2f}, {ry:.2f})')
    for topic, grid in grids.items():
        res, ox, oy = grid.info.resolution, grid.info.origin.position.x, grid.info.origin.position.y
        w, h = grid.info.width, grid.info.height
        counts = {}
        for dy in range(-9, 10):
            for dx in range(-11, 12):
                i, j = int((rx + dx * .05 - ox) / res), int((ry + dy * .05 - oy) / res)
                if 0 <= i < w and 0 <= j < h:
                    v = grid.data[j * w + i]
                    counts[v] = counts.get(v, 0) + 1
        i, j = int((rx - ox) / res), int((ry - oy) / res)
        centre = grid.data[j * w + i] if 0 <= i < w and 0 <= j < h else 'outside grid'
        print(f'{topic}: centre={centre}; under footprint {{value: cells}}={dict(sorted(counts.items()))}')
    inside = 0
    for m in scans:
        for k, d in enumerate(m.ranges):
            a = m.angle_min + k * m.angle_increment
            if (math.isfinite(d) and d >= m.range_min and abs(d * math.cos(a)) <= .52
                    and abs(d * math.sin(a)) <= .44):
                inside += 1
    print(f'/merged: {len(scans)} scans, {inside / max(len(scans), 1):.1f} points/scan inside footprint')
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
