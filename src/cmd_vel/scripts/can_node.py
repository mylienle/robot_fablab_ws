#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""CAN driver node: motor control, wheel odometry, RFID/MQTT."""

import csv
import math
import os
import struct
import subprocess
import sys
from datetime import datetime

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseWithCovarianceStamped
from nav_msgs.msg import Odometry
from tf_transformations import euler_from_quaternion
from utils.msg import CmdVel, PoseRobot

from waveshare_can import WaveshareCAN
from wheel_odometry import WheelOdometry

PI = math.pi

RFID_DATABASE = {
    bytes([0xd2, 0x0f, 0x49, 0x2e, 0xba, 0x55, 0xaa, 0xc8]): ('HOAI PHU', 'Phu'),
    bytes([0xd2, 0xb1, 0x3d, 0x05, 0x5b, 0x55, 0xaa, 0xc8]): ('MINH KY', 'Ky'),
    bytes([0xfa, 0xdc, 0x02, 0xcd, 0xe9, 0x55, 0xaa, 0xc8]): ('QUANG DUY', 'Duy'),
    bytes([0xef, 0xa8, 0x98, 0x1e, 0xc1, 0x55, 0xaa, 0xc8]): ('CHI THIEN', 'Thien'),
    bytes([0xb6, 0x87, 0x13, 0x2b, 0x09, 0x55, 0xaa, 0xc8]): ('VAN LOI', 'Loi'),
    bytes([0xc2, 0xbf, 0xb0, 0x2e, 0xe3, 0x55, 0xaa, 0xc8]): ('BACH THU', 'Thu'),
    bytes([0xd2, 0xb8, 0x3d, 0x04, 0x5b, 0x55, 0xaa, 0xc8]): ('DINH HUY', 'Huy'),
}


class CanNode(Node):
    def __init__(self):
        super().__init__('Can_node')

        self.mode = self.declare_parameter('mode', 1).value
        self.calib = self.declare_parameter('calib', 0).value
        self.cycle_transmit = self.declare_parameter('cycle_transmit', 0.05).value

        self.yaw_angle = 0.0
        self.right_wheel_velocity = 0
        self.left_wheel_velocity = 0
        self.theta_yaw = 0.0
        self.cnt_receive_odom = 0
        self.cnt_receive_imu = 0
        self.cnt_send = 0
        self.right_mps = 0.0
        self.left_mps = 0.0
        self.v_left = 0.0
        self.v_right = 0.0
        self.quaternion_yaw = 0.0
        self._csv_path = None
        self._csv_header_written = False
        self._should_exit = False

        self.odom = WheelOdometry()
        self.can = WaveshareCAN('/dev/usbcan', 2000000, 2.0)

        self.odom_pub = self.create_publisher(Odometry, 'wheel_odometry', 10)
        self.pose_pub = self.create_publisher(PoseRobot, 'pose_robot', 10)
        self.guidance_pub = self.create_publisher(CmdVel, 'Guidance', 10)

        self.create_subscription(CmdVel, 'Cmd_vel', self._callback_vel, 10)
        self.create_subscription(
            PoseWithCovarianceStamped, 'amcl_pose', self._callback_amcl_pose, 10)

        self.can.open()
        self.can.start_receive_loop(self._process_frame)

        self.get_logger().info('mode = %d', self.mode)
        self._send_mode(self.mode)

        self.create_timer(0.1, self._cnt_bytes)
        self.create_timer(self.cycle_transmit, self._transmit_stm)
        self.create_timer(0.2, self._monitor_mode)

    @staticmethod
    def _mqtt_scripts_dir():
        from ament_index_python.packages import get_package_share_directory
        return os.path.join(get_package_share_directory('mqtt_bridge'), 'scripts')

    def _publish_mqtt_message(self, user_name, mqtt_msg, timestamp):
        if self._should_exit:
            return
        script_dir = self._mqtt_scripts_dir()
        cmd = (
            f'cd "{script_dir}" && setsid timeout 2 python3 name_publisher.py '
            f'"{mqtt_msg}" "{user_name}" "{timestamp}" &'
        )
        subprocess.Popen(cmd, shell=True)

    @staticmethod
    def _convert_pulse(velocity):
        wheel_radius = 100
        pulse_per_revolution = 10000
        return int(pulse_per_revolution * velocity * 1000 / (2 * PI * wheel_radius))

    @staticmethod
    def _convert_velocity_from_pulse(pulse):
        wheel_radius = 100.0
        pulse_per_revolution = 10000
        circumference_mm = 2.0 * PI * wheel_radius
        return (float(pulse) * circumference_mm) / (float(pulse_per_revolution) * 1000)

    def _send_vel(self):
        data = struct.pack('<ii', self.left_wheel_velocity, self.right_wheel_velocity)
        self.can.send(0x030, list(data))

    def _callback_vel(self, msg):
        self.v_left = msg.v_left * 20
        self.v_right = msg.v_right * 20
        self.left_wheel_velocity = self._convert_pulse(self.v_left)
        self.right_wheel_velocity = self._convert_pulse(self.v_right)
        if self.mode == 2:
            self._send_vel()

    def _callback_amcl_pose(self, msg):
        q = msg.pose.pose.orientation
        _, _, yaw = euler_from_quaternion([q.x, q.y, q.z, q.w])
        self.theta_yaw = yaw * 180 / PI

    @staticmethod
    def _hex_to_signed(data, start_idx):
        value = (data[start_idx] << 8) | data[start_idx + 1]
        if value >= 0x8000:
            value -= 0x10000
        return value

    def _publish_yaw(self):
        msg = PoseRobot()
        msg.yaw = self.yaw_angle
        self.pose_pub.publish(msg)

    def _process_frame(self, can_id, data):
        if can_id == 0x19:
            key = bytes(data)
            entry = RFID_DATABASE.get(key)
            timestamp = datetime.now().strftime('%H:%M:%S')
            if entry:
                full_name, short_name = entry
                self.get_logger().info('RFID detected: %s', full_name)
                self._publish_mqtt_message(full_name, short_name, timestamp)
            else:
                self.get_logger().info('Unknown RFID data')
        elif can_id == 0x15 and len(data) >= 8:
            qw = self._hex_to_signed(data, 0) / 10000.0
            qx = self._hex_to_signed(data, 2) / 10000.0
            qy = self._hex_to_signed(data, 4) / 10000.0
            qz = self._hex_to_signed(data, 6) / 10000.0
            _, _, self.quaternion_yaw = euler_from_quaternion([qx, qy, qz, qw])
            self.cnt_receive_imu += 1
        elif can_id == 0x13 and len(data) >= 6:
            self.cnt_receive_imu += 1
        elif can_id == 0x11 and len(data) == 8:
            left_vel = struct.unpack('<i', bytes(data[0:4]))[0]
            right_vel = struct.unpack('<i', bytes(data[4:8]))[0]
            self.left_mps = self._convert_velocity_from_pulse(left_vel)
            self.right_mps = self._convert_velocity_from_pulse(right_vel)
            self.odom.update(
                self.left_mps, self.right_mps, self.odom_pub, self.get_clock())
            self.cnt_receive_odom += 1

    def _save_csv(self):
        if self._csv_path is None:
            self._csv_path = f"/tmp/can_data_{datetime.now().strftime('%Y%m%d_%H%M%S')}.csv"
            self.get_logger().info('CSV file created: %s', self._csv_path)

        write_header = not self._csv_header_written and not os.path.exists(self._csv_path)
        with open(self._csv_path, 'a', newline='') as f:
            writer = csv.writer(f)
            if write_header:
                writer.writerow([
                    'Timestamp', 'IMU_Packages_per_sec', 'Odom_Packages_per_sec',
                    'Send_Packages_per_sec', 'Yaw_Angle', 'Left_Velocity_mps',
                    'Right_Velocity_mps', 'x', 'y', 'quaternion_yaw',
                    'Left_Velocity_LOS', 'Right_Velocity_LOS', 'theta_yaw',
                ])
                self._csv_header_written = True
            writer.writerow([
                datetime.now().strftime('%Y-%m-%d %H:%M:%S.%f')[:-3],
                self.cnt_receive_imu, self.cnt_receive_odom, self.cnt_send,
                f'{self.yaw_angle:.2f}',
                f'{self.left_mps / 20:.4f}', f'{self.right_mps / 20:.4f}',
                f'{self.odom.x:.4f}', f'{self.odom.y:.4f}',
                f'{self.quaternion_yaw:.4f}',
                f'{self.v_left / 20:.4f}', f'{self.v_right / 20:.4f}',
                f'{self.theta_yaw:.4f}',
            ])

    def _cnt_bytes(self):
        self._save_csv()
        if not self._should_exit:
            script_dir = self._mqtt_scripts_dir()
            cmd = (
                f'cd "{script_dir}" && nohup python3 telemetry_publisher.py '
                f'{self.cnt_receive_imu} {self.cnt_receive_odom} {self.cnt_send} '
                f'>/dev/null 2>&1 &'
            )
            subprocess.Popen(cmd, shell=True)
        self.cnt_receive_imu = 0
        self.cnt_receive_odom = 0
        self.cnt_send = 0

    def _transmit_stm(self):
        self.can.send(0x050, [1, 0, 0, 0, 0, 0, 0, 0])
        self.cnt_send += 1
        self._publish_yaw()
        vel = CmdVel()
        vel.v_left_stm = self.left_mps
        vel.v_right_stm = self.right_mps
        self.guidance_pub.publish(vel)

    def _send_mode(self, mode):
        payload = struct.pack('<i', mode)
        self.can.send(0x020, list(payload))
        if mode == 1:
            self.can.send(0x020, [1, 0, 0, 0, 0, 0, 0, 0])
        elif mode == 2:
            self.can.send(0x020, [2, 0, 0, 0, 0, 0, 0, 0])

    def _monitor_mode(self):
        new_mode = self.get_parameter('mode').value
        if new_mode != self.mode:
            self.mode = new_mode
            self.get_logger().warn('Mode changed at runtime to: %d', self.mode)
            self._send_mode(self.mode)

    def destroy_node(self):
        self._should_exit = True
        self.can.close()
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = CanNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
