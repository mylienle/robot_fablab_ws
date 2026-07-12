#!/usr/bin/env python3
"""Encoder-based wheel odometry."""

import math
import threading

from geometry_msgs.msg import Quaternion
from nav_msgs.msg import Odometry
from tf_transformations import quaternion_from_euler

PI = math.pi
WHEEL_BASE = 0.57
DT_MAX = 0.2


class WheelOdometry:
    def __init__(self):
        self.lock = threading.Lock()
        self.x = 0.0
        self.y = 0.0
        self.wheel_yaw = 0.0
        self._last_time = None

    @staticmethod
    def _normalize_angle(a):
        return math.atan2(math.sin(a), math.cos(a))

    def update(self, vel_left, vel_right, publisher, clock):
        with self.lock:
            v_l = -vel_left / 20.0
            v_r = vel_right / 20.0
            if abs(v_l) < 1e-3:
                v_l = 0.0
            if abs(v_r) < 1e-3:
                v_r = 0.0

            now = clock.now()
            if self._last_time is None:
                self._last_time = now
            dt = (now - self._last_time).nanoseconds / 1e9
            if dt <= 0.0 or not math.isfinite(dt):
                dt = 1e-3
            if dt > DT_MAX:
                dt = DT_MAX
            self._last_time = now

            v = (v_r + v_l) / 2.0
            omega = (v_r - v_l) / WHEEL_BASE
            yaw_old = self.wheel_yaw

            if abs(omega) < 5e-3:
                self.x += v * math.cos(yaw_old) * dt
                self.y += v * math.sin(yaw_old) * dt
            else:
                r = v / omega
                self.x += r * (math.sin(yaw_old + omega * dt) - math.sin(yaw_old))
                self.y += -r * (math.cos(yaw_old + omega * dt) - math.cos(yaw_old))

            self.wheel_yaw = self._normalize_angle(yaw_old + omega * dt)

            odom = Odometry()
            odom.header.stamp = now.to_msg()
            odom.header.frame_id = 'odom'
            odom.child_frame_id = 'base_footprint'
            odom.pose.pose.position.x = self.x
            odom.pose.pose.position.y = self.y
            q = quaternion_from_euler(0, 0, self.wheel_yaw)
            odom.pose.pose.orientation = Quaternion(
                x=q[0], y=q[1], z=q[2], w=q[3])
            odom.twist.twist.linear.x = v
            odom.twist.twist.angular.z = omega
            odom.pose.covariance[0] = 0.05
            odom.pose.covariance[7] = 0.05
            odom.pose.covariance[35] = 0.5
            odom.twist.covariance[0] = 0.2
            odom.twist.covariance[35] = 1.0
            publisher.publish(odom)
