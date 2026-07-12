#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Waypoint navigation node (LOS + PID)."""

import math
import os
import subprocess
import sys

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile
from geometry_msgs.msg import PoseWithCovarianceStamped
from tf_transformations import euler_from_quaternion
from utils.msg import CmdVel, Waypoints

from pid import PID

PI = math.pi


class GuidanceNode(Node):
    def __init__(self):
        super().__init__('Guidance_node')

        self.pid_controller = PID()
        self.is_home = False
        self.has_published_arrival = False
        self.wp = []
        self.cnt = 0

        self.alpha_k = 0.0
        self.s_k_1 = 0.0
        self.cross_track = 0.0
        self.long_track = 0.0
        self.delta_max = 0.8
        self.delta_min = 0.5
        self.target_heading = 0.0
        self.heading_error = 0.0
        self.angular_z = 0.0
        self.linear_x = 0.0
        self.dist_to_goal = 0.0
        self.perc_dist = 0.0
        self.filtered_angular_z = 0.0
        self.x = 0.0
        self.y = 0.0
        self.theta = 0.0

        self.linear_speed = self.declare_parameter('linear_speed', 0.3).value
        self.angular_speed = self.declare_parameter('angular_speed', 0.5).value
        self.goal_radius = self.declare_parameter('goal_radius', 0.3).value
        self.goal_radius_goal = self.declare_parameter('goal_radius_goal', 0.3).value
        self.cycle = self.declare_parameter('cycle', 0.1).value
        self.max_linear_speed = self.declare_parameter('linear_speed_max', 0.5).value
        self.max_angular_speed = self.declare_parameter('angular_speed_max', 1.0).value
        self.kd = self.declare_parameter('KD', 0.7).value
        self.drive = self.declare_parameter('drive', 1).value
        self.min_speed = self.declare_parameter('min_speed_linear', 0.15).value
        self.direct = self.declare_parameter('direct', 1).value
        self.waypoint_mode = self.declare_parameter('waypoint_mode', 1).value
        self.waypoints_topic = self.declare_parameter('waypoints_topic', 'waypoints').value
        self.waypoints_x = self.declare_parameter('waypoints_x', '').value
        self.waypoints_y = self.declare_parameter('waypoints_y', '').value

        self.get_logger().info(
            'Linear_speed_max=%.2f, Angular_speed_max=%.2f, goal_radius=%.2f, '
            'goal_radius_goal=%.2f, KD=%.2f',
            self.max_linear_speed, self.max_angular_speed,
            self.goal_radius, self.goal_radius_goal, self.kd,
        )

        self.pub = self.create_publisher(CmdVel, 'Cmd_vel', 10)
        self.create_subscription(
            PoseWithCovarianceStamped, 'amcl_pose', self._callback_pose, 10)

        if self.waypoint_mode == 0:
            self._load_waypoints_from_params()
        elif self.waypoint_mode == 1:
            self.get_logger().warn('=== WAYPOINT MODE: Reading from TOPIC (MQTT) ===')
            self.create_subscription(
                Waypoints, self.waypoints_topic, self._callback_wp, QoSProfile(depth=100))
            self.get_logger().info('Subscribed to waypoints topic: %s', self.waypoints_topic)
        else:
            self.get_logger().error('Invalid waypoint_mode=%d', self.waypoint_mode)

        self.create_timer(self.cycle, self._control_vel)
        self.get_logger().info('=== Guidance node ready ===')

    @staticmethod
    def _low_pass_filter(pre_value, new_value, alpha=0.2):
        return alpha * new_value + (1 - alpha) * pre_value

    @staticmethod
    def _normalize_angle(angle):
        angle = math.fmod(angle + PI, 2.0 * PI)
        if angle < 0:
            angle += 2.0 * PI
        return angle - PI

    @staticmethod
    def _limit(value, min_val, max_val):
        return max(min_val, min(max_val, value))

    def _get_heading(self, x1, y1, x2, y2):
        return math.atan2(y2 - y1, x2 - x1)

    def _control_los(self, goal_x, goal_y, previous_x, previous_y):
        self.alpha_k = self._get_heading(previous_x, previous_y, goal_x, goal_y)
        self.s_k_1 = ((goal_x - previous_x) * math.cos(self.alpha_k) +
                      (goal_y - previous_y) * math.sin(self.alpha_k))

        self.cross_track = (
            (-(self.x - previous_x) * math.sin(self.alpha_k) +
             (self.y - previous_y) * math.cos(self.alpha_k)) * self.direct)
        self.long_track = (
            (self.x - previous_x) * math.cos(self.alpha_k) +
            (self.y - previous_y) * math.sin(self.alpha_k))
        delta = (self.delta_max - self.delta_min) * math.exp(
            -0.7 * abs(self.cross_track)) + self.delta_min

        if not hasattr(self, '_prev_target_heading'):
            self._prev_target_heading = 0.0
        target_heading_raw = self._normalize_angle(
            self.alpha_k + math.atan(-self.cross_track / delta))
        target_heading = self._low_pass_filter(
            self._prev_target_heading, target_heading_raw, 0.8)
        target_heading = self._normalize_angle(target_heading)
        self._prev_target_heading = target_heading
        self.heading_error = self._normalize_angle(target_heading - self.theta)

        self.filtered_angular_z = self.pid_controller.pid(
            self.heading_error, self.angular_speed, self.kd, self.get_clock())
        self.filtered_angular_z = self._limit(
            self.filtered_angular_z, -self.max_angular_speed, self.max_angular_speed)

        self.dist_to_goal = abs(self.s_k_1 - self.long_track)
        self.perc_dist = abs(self.s_k_1 - self.long_track) / self.s_k_1 if self.s_k_1 else 0.0

        if self.cnt == 0:
            if abs(self.heading_error) > 0.5:
                self.linear_x = 0.0
            elif abs(self.heading_error) > 0.1:
                self.linear_x = self._limit(
                    self.max_linear_speed * math.exp(-3 * abs(self.heading_error)),
                    self.min_speed, self.max_linear_speed)
            else:
                self.linear_x = self._limit(
                    self.linear_speed * self.perc_dist,
                    self.min_speed, self.max_linear_speed)
        else:
            if abs(self.heading_error) > 0.5:
                self.linear_x = self._limit(
                    self.max_linear_speed * math.exp(-3 * abs(self.heading_error)),
                    self.min_speed, self.max_linear_speed)
            else:
                self.linear_x = self._limit(
                    self.linear_speed * self.perc_dist,
                    self.min_speed, self.max_linear_speed)

        self.filtered_angular_z = self._low_pass_filter(
            self.angular_z, self.filtered_angular_z)
        self.angular_z = self.filtered_angular_z

        wheel_base = 0.57
        v = self.linear_x
        omega = self.angular_z
        kappa = omega / abs(v) if abs(v) > 1e-6 else 0.0
        v_limit = self.max_linear_speed / (1.0 + (wheel_base / 2.0) * abs(kappa))
        if abs(v) > v_limit:
            v = v_limit if v > 0 else -v_limit
            self.get_logger().info(
                '[LOS] linear_x=%.4f, angular_z=%.4f, kappa=%.4f, v_limit=%.4f',
                self.linear_x, self.angular_z, kappa, v_limit)
        self.linear_x = v

    def _transfer_wp(self):
        if not self.wp:
            self.linear_x = 0.0
            self.angular_z = 0.0
            return
        if len(self.wp) == 1:
            self.linear_x = 0.0
            self.angular_z = 0.0
            return

        if self.cnt + 1 >= len(self.wp):
            self.linear_x = 0.0
            self.angular_z = 0.0
            self.is_home = True
        else:
            gx, gy = self.wp[self.cnt + 1]
            px, py = self.wp[self.cnt]
            self._control_los(gx, gy, px, py)

        approaching_final = len(self.wp) >= 2 and (self.cnt + 1 == len(self.wp) - 1)
        goal_radius_eff = self.goal_radius_goal if approaching_final else self.goal_radius

        if (self.dist_to_goal <= goal_radius_eff and
                (self.cnt != 0 or abs(self.heading_error) < 0.2)):
            self.cnt += 1
            if self.cnt + 1 >= len(self.wp):
                if not self.has_published_arrival:
                    self.get_logger().warn('REACHED FINAL DESTINATION - publishing MQTT arrival')
                    script_dir = os.path.join(
                        self._mqtt_share_dir(), 'scripts')
                    cmd = f'cd "{script_dir}" && python3 publish_arrival.py'
                    result = subprocess.call(cmd, shell=True)
                    if result != 0:
                        self.get_logger().error('Failed to publish arrival (exit %d)', result)
                    self.has_published_arrival = True
                self.linear_x = 0.0
                self.angular_z = 0.0

    def _control_vel(self):
        self._transfer_wp()
        wheel_base = 0.57
        v = self.linear_x
        omega = self.angular_z
        kappa = omega / abs(v) if abs(v) > 1e-6 else 0.0
        v_limit = self.max_linear_speed / (1.0 + (wheel_base / 2.0) * abs(kappa))
        if abs(v) > v_limit:
            v = v_limit if v > 0 else -v_limit
        self.linear_x = v

        cmd = CmdVel()
        cmd.v_left = -(self.linear_x - (self.angular_z * wheel_base / 2)) * self.drive
        cmd.v_right = (self.linear_x + (self.angular_z * wheel_base / 2)) * self.drive
        if not self.is_home:
            self.pub.publish(cmd)

    def _callback_pose(self, msg):
        self.x = msg.pose.pose.position.x
        self.y = msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        _, _, yaw = euler_from_quaternion([q.x, q.y, q.z, q.w])
        self.theta = yaw

    def _callback_wp(self, msg):
        if self.has_published_arrival and self.wp:
            self.get_logger().warn('NEW MISSION - resetting waypoints')
            self.wp.clear()
            self.cnt = 0
            self.has_published_arrival = False
            self.linear_x = 0.0
            self.angular_z = 0.0

        if not self.wp:
            self.wp.append((self.x, self.y))
            self.has_published_arrival = False
            self.is_home = False
            self.get_logger().warn(
                'Added STARTING position as wp[0]: (%.3f, %.3f)', self.x, self.y)

        self.wp.append((msg.direction_x, msg.direction_y))
        self.get_logger().info(
            'Received waypoint #%d: (%.3f, %.3f)',
            len(self.wp) - 1, msg.direction_x, msg.direction_y)

    def _load_waypoints_from_params(self):
        self.get_logger().warn('=== WAYPOINT MODE: Reading from LAUNCH FILE PARAMS ===')
        if not self.waypoints_x or not self.waypoints_y:
            self.get_logger().warn('waypoint_mode=0 but no waypoints_x/waypoints_y found')
            return
        self.wp.append((self.x, self.y))
        xs = [float(v.strip()) for v in self.waypoints_x.split(',') if v.strip()]
        ys = [float(v.strip()) for v in self.waypoints_y.split(',') if v.strip()]
        if len(xs) == len(ys):
            for xi, yi in zip(xs, ys):
                self.wp.append((xi, yi))
        self.get_logger().warn('Total waypoints loaded: %d', len(self.wp))

    @staticmethod
    def _mqtt_share_dir():
        from ament_index_python.packages import get_package_share_directory
        return get_package_share_directory('mqtt_bridge')


def main(args=None):
    rclpy.init(args=args)
    node = GuidanceNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
