#!/usr/bin/env python3
"""Publish initial pose to AMCL from YAML config."""

import time

import rclpy
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile
from geometry_msgs.msg import PoseWithCovarianceStamped
import yaml
from ament_index_python.packages import get_package_share_directory


class SetInitialPoseNode(Node):
    def __init__(self):
        super().__init__('set_initial_pose')
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub = self.create_publisher(PoseWithCovarianceStamped, '/initialpose', qos)

        self.get_logger().warn('Waiting 3 seconds for AMCL to be ready...')
        time.sleep(3.0)

        yaml_file = get_package_share_directory('robot_fablab') + '/config/initial_pose.yaml'
        with open(yaml_file, 'r', encoding='utf-8') as f:
            config = yaml.safe_load(f)

        pose_msg = PoseWithCovarianceStamped()
        pose_msg.header.frame_id = config['header']['frame_id']
        pose_msg.header.stamp = self.get_clock().now().to_msg()

        pos = config['pose']['pose']['position']
        ori = config['pose']['pose']['orientation']
        pose_msg.pose.pose.position.x = float(pos['x'])
        pose_msg.pose.pose.position.y = float(pos['y'])
        pose_msg.pose.pose.position.z = float(pos['z'])
        pose_msg.pose.pose.orientation.x = float(ori['x'])
        pose_msg.pose.pose.orientation.y = float(ori['y'])
        pose_msg.pose.pose.orientation.z = float(ori['z'])
        pose_msg.pose.pose.orientation.w = float(ori['w'])
        pose_msg.pose.covariance = [float(v) for v in config['pose']['covariance']]

        self.pub.publish(pose_msg)
        self.get_logger().info('Published initial pose from YAML')
        time.sleep(1.0)


def main(args=None):
    rclpy.init(args=args)
    node = SetInitialPoseNode()
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
