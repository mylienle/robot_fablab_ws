#!/usr/bin/env python
# -*- coding: utf-8 -*-
"""Fake differential-drive robot for dev without hardware."""

import math

import rospy
import tf.transformations
from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped
from nav_msgs.msg import Odometry
from utils.msg import cmd_vel
import tf2_ros


class FakeRobotSim(object):
    def __init__(self):
        rospy.init_node("fake_robot_sim")

        self.x = rospy.get_param("~initial_x", 0.0)
        self.y = rospy.get_param("~initial_y", 0.0)
        self.theta = rospy.get_param("~initial_yaw", 0.0)
        self.wheel_base = rospy.get_param("~wheel_base", 0.57)
        self.drive = rospy.get_param("~drive", 1.0)
        self.rate_hz = rospy.get_param("~rate_hz", 20.0)

        self.last_cmd = None

        rospy.Subscriber("Cmd_vel", cmd_vel, self._cmd_cb, queue_size=1)
        self.amcl_pub = rospy.Publisher("amcl_pose", PoseWithCovarianceStamped, queue_size=1)
        self.odom_pub = rospy.Publisher("odom", Odometry, queue_size=1)
        self.tf_broadcaster = tf2_ros.TransformBroadcaster()
        self._publish_map_to_odom()

        rospy.Timer(rospy.Duration(1.0 / self.rate_hz), self._update)
        rospy.loginfo(
            "fake_robot_sim ready at (%.2f, %.2f, %.2f rad)",
            self.x, self.y, self.theta,
        )

    def _publish_map_to_odom(self):
        static_broadcaster = tf2_ros.StaticTransformBroadcaster()
        transform = TransformStamped()
        transform.header.stamp = rospy.Time.now()
        transform.header.frame_id = "map"
        transform.child_frame_id = "odom"
        transform.transform.rotation.w = 1.0
        static_broadcaster.sendTransform(transform)

    def _cmd_cb(self, msg):
        self.last_cmd = msg

    def _update(self, _event):
        dt = 1.0 / self.rate_hz
        if self.last_cmd is not None:
            left = self.last_cmd.v_left / self.drive
            right = self.last_cmd.v_right / self.drive
            linear = (right + left) / 2.0
            angular = (right - left) / self.wheel_base

            self.x += linear * math.cos(self.theta) * dt
            self.y += linear * math.sin(self.theta) * dt
            self.theta += angular * dt

        now = rospy.Time.now()
        quaternion = tf.transformations.quaternion_from_euler(0.0, 0.0, self.theta)

        pose_msg = PoseWithCovarianceStamped()
        pose_msg.header.stamp = now
        pose_msg.header.frame_id = "map"
        pose_msg.pose.pose.position.x = self.x
        pose_msg.pose.pose.position.y = self.y
        pose_msg.pose.pose.orientation.x = quaternion[0]
        pose_msg.pose.pose.orientation.y = quaternion[1]
        pose_msg.pose.pose.orientation.z = quaternion[2]
        pose_msg.pose.pose.orientation.w = quaternion[3]
        self.amcl_pub.publish(pose_msg)

        odom_msg = Odometry()
        odom_msg.header.stamp = now
        odom_msg.header.frame_id = "odom"
        odom_msg.child_frame_id = "base_footprint"
        odom_msg.pose.pose = pose_msg.pose.pose
        self.odom_pub.publish(odom_msg)

        odom_tf = TransformStamped()
        odom_tf.header.stamp = now
        odom_tf.header.frame_id = "odom"
        odom_tf.child_frame_id = "base_footprint"
        odom_tf.transform.translation.x = self.x
        odom_tf.transform.translation.y = self.y
        odom_tf.transform.rotation.x = quaternion[0]
        odom_tf.transform.rotation.y = quaternion[1]
        odom_tf.transform.rotation.z = quaternion[2]
        odom_tf.transform.rotation.w = quaternion[3]
        self.tf_broadcaster.sendTransform(odom_tf)


if __name__ == "__main__":
    try:
        FakeRobotSim()
        rospy.spin()
    except rospy.ROSInterruptException:
        pass
