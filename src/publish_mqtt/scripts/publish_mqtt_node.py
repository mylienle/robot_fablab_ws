#!/usr/bin/env python3
"""Publish robot pose and velocity to MQTT via helper scripts."""

import os
import subprocess

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseWithCovarianceStamped
from tf_transformations import euler_from_quaternion
from utils.msg import CmdVel

PI = 3.14159265358979323846


class PublishMqttNode(Node):
    def __init__(self):
        super().__init__('Mqtt')
        self.theta = 0.0
        self.vel_left = 0.0
        self.vel_right = 0.0
        self.pos_x = 0.0
        self.pos_y = 0.0
        self._should_exit = False

        self.create_subscription(
            PoseWithCovarianceStamped, 'amcl_pose', self._callback_pose, 10)
        self.create_subscription(CmdVel, 'Guidance', self._callback_vel_stm, 10)
        self.create_timer(0.5, self._publish_mqtt)

    @staticmethod
    def _mqtt_scripts_dir():
        from ament_index_python.packages import get_package_share_directory
        return os.path.join(get_package_share_directory('mqtt_bridge'), 'scripts')

    def _run_script(self, script_name, args=''):
        if self._should_exit:
            return
        script_dir = self._mqtt_scripts_dir()
        cmd = f'cd "{script_dir}" && setsid timeout 2 python3 {script_name}{args} &'
        subprocess.Popen(cmd, shell=True)

    def _callback_pose(self, msg):
        self.pos_x = msg.pose.pose.position.x
        self.pos_y = msg.pose.pose.position.y
        q = msg.pose.pose.orientation
        _, _, yaw = euler_from_quaternion([q.x, q.y, q.z, q.w])
        self.theta = yaw * 180 / PI

    def _callback_vel_stm(self, msg):
        self.vel_left = msg.v_left_stm
        self.vel_right = msg.v_right_stm

    def _publish_mqtt(self):
        self._run_script(
            'location_publisher.py',
            f' {self.pos_x} {self.pos_y} {self.theta}')
        self._run_script(
            'velocity_publisher.py',
            f' {self.vel_left:.6f} {self.vel_right:.6f}')

    def destroy_node(self):
        self._should_exit = True
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = PublishMqttNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
