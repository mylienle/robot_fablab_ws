#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Fake differential-drive robot for dev without hardware."""

import math

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped
from nav_msgs.msg import Odometry
from utils.msg import CmdVel
import tf2_ros
from tf_transformations import quaternion_from_euler


class FakeRobotSim(Node):
    def __init__(self):
        super().__init__('fake_robot_sim')

        self.x = self.declare_parameter('initial_x', 0.0).value
        self.y = self.declare_parameter('initial_y', 0.0).value
        self.theta = self.declare_parameter('initial_yaw', 0.0).value
        self.wheel_base = self.declare_parameter('wheel_base', 0.57).value
        self.drive = self.declare_parameter('drive', 1.0).value
        self.rate_hz = self.declare_parameter('rate_hz', 20.0).value

        self.last_cmd = None

        self.create_subscription(CmdVel, 'Cmd_vel', self._cmd_cb, 1)
        self.amcl_pub = self.create_publisher(PoseWithCovarianceStamped, 'amcl_pose', 1)
        self.odom_pub = self.create_publisher(Odometry, 'odom', 1)
        self.tf_broadcaster = tf2_ros.TransformBroadcaster(self)
        self._publish_map_to_odom()

        self.create_timer(1.0 / self.rate_hz, self._update)
        self.get_logger().info(
            'fake_robot_sim ready at (%.2f, %.2f, %.2f rad)',
            self.x, self.y, self.theta,
        )

    def _publish_map_to_odom(self):
        static_broadcaster = tf2_ros.StaticTransformBroadcaster(self)
        transform = TransformStamped()
        transform.header.stamp = self.get_clock().now().to_msg()
        transform.header.frame_id = 'map'
        transform.child_frame_id = 'odom'
        transform.transform.rotation.w = 1.0
        static_broadcaster.sendTransform(transform)

    def _cmd_cb(self, msg):
        self.last_cmd = msg

    def _update(self):
        dt = 1.0 / self.rate_hz
        if self.last_cmd is not None:
            left = self.last_cmd.v_left / self.drive
            right = self.last_cmd.v_right / self.drive
            linear = (right + left) / 2.0
            angular = (right - left) / self.wheel_base

            self.x += linear * math.cos(self.theta) * dt
            self.y += linear * math.sin(self.theta) * dt
            self.theta += angular * dt

        now = self.get_clock().now()
        quaternion = quaternion_from_euler(0.0, 0.0, self.theta)

        pose_msg = PoseWithCovarianceStamped()
        pose_msg.header.stamp = now.to_msg()
        pose_msg.header.frame_id = 'map'
        pose_msg.pose.pose.position.x = self.x
        pose_msg.pose.pose.position.y = self.y
        pose_msg.pose.pose.orientation.x = quaternion[0]
        pose_msg.pose.pose.orientation.y = quaternion[1]
        pose_msg.pose.pose.orientation.z = quaternion[2]
        pose_msg.pose.pose.orientation.w = quaternion[3]
        self.amcl_pub.publish(pose_msg)

        odom_msg = Odometry()
        odom_msg.header.stamp = now.to_msg()
        odom_msg.header.frame_id = 'odom'
        odom_msg.child_frame_id = 'base_footprint'
        odom_msg.pose.pose = pose_msg.pose.pose
        self.odom_pub.publish(odom_msg)

        odom_tf = TransformStamped()
        odom_tf.header.stamp = now.to_msg()
        odom_tf.header.frame_id = 'odom'
        odom_tf.child_frame_id = 'base_footprint'
        odom_tf.transform.translation.x = self.x
        odom_tf.transform.translation.y = self.y
        odom_tf.transform.rotation.x = quaternion[0]
        odom_tf.transform.rotation.y = quaternion[1]
        odom_tf.transform.rotation.z = quaternion[2]
        odom_tf.transform.rotation.w = quaternion[3]
        self.tf_broadcaster.sendTransform(odom_tf)


def main(args=None):
    rclpy.init(args=args)
    node = FakeRobotSim()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
