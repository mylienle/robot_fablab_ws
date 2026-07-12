#!/usr/bin/env python3
"""Front-sector LiDAR obstacle detector."""

import math

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan


class ObstacleDetector(Node):
    def __init__(self):
        super().__init__('front_obstacle_detector')
        self.front_angle_range = self.declare_parameter('front_angle_range', 15.0).value
        self.obstacle_threshold = self.declare_parameter('obstacle_threshold', 0.8).value
        self.create_subscription(LaserScan, '/scan', self._scan_callback, 10)

    def _scan_callback(self, msg):
        total_beams = len(msg.ranges)
        angle_increment = msg.angle_increment
        angle_min = msg.angle_min
        range_rad = self.front_angle_range * math.pi / 180.0

        start_idx = int((0 - range_rad - angle_min) / angle_increment)
        end_idx = int((0 + range_rad - angle_min) / angle_increment)
        start_idx = max(0, start_idx)
        end_idx = min(total_beams - 1, end_idx)

        obstacle_detected = False
        min_dist = 10.0

        for i in range(start_idx, end_idx + 1):
            d = msg.ranges[i]
            if math.isnan(d) or math.isinf(d):
                continue
            min_dist = min(min_dist, d)
            if d < self.obstacle_threshold:
                obstacle_detected = True

        if obstacle_detected:
            self.get_logger().warn('OBSTACLE AHEAD! Closest distance: %.2f m', min_dist)
        else:
            self.get_logger().info('Clear ahead. Min dist: %.2f m', min_dist)


def main(args=None):
    rclpy.init(args=args)
    node = ObstacleDetector()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
