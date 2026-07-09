#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import json
import os
import time

import paho.mqtt.client as mqtt
import rclpy
import serial
from rclpy.node import Node

MQTT_HOST = os.environ.get("MQTT_HOST", "45.117.177.157")
MQTT_PORT = int(os.environ.get("MQTT_PORT", "1883"))
MQTT_KEEPALIVE_INTERVAL = 5
MQTT_USERNAME = os.environ.get("MQTT_USERNAME", "client")
MQTT_PASSWORD = os.environ.get("MQTT_PASSWORD", "viam1234")
MQTT_TOPIC = "robot/xoay"

CAN_PORT = "/dev/usbcan"
CAN_BAUDRATE = 2000000
CAN_ID = 0x40


class MqttXoaySubscriber(Node):
    def __init__(self):
        super().__init__('mqtt_xoay_subscriber')
        self.get_logger().info('=== Starting Xoay Subscriber ===')
        self.get_logger().info('Listening to topic: %s', MQTT_TOPIC)

        self.mqttc = mqtt.Client()
        self.mqttc.username_pw_set(MQTT_USERNAME, MQTT_PASSWORD)
        self.mqttc.on_connect = self._on_connect
        self.mqttc.on_subscribe = self._on_subscribe
        self.mqttc.on_message = self._on_message

        try:
            self.mqttc.connect(MQTT_HOST, MQTT_PORT, MQTT_KEEPALIVE_INTERVAL)
            self.get_logger().info('Connecting MQTT broker %s:%d ...', MQTT_HOST, MQTT_PORT)
        except Exception as e:
            self.get_logger().error("Can't connect to MQTT broker: %s", str(e))
            raise

        self.create_timer(0.1, self._mqtt_loop)

    def _on_connect(self, client, userdata, flags, rc):
        self.get_logger().info('Connect to MQTT broker success (rc=%s)', str(rc))
        client.subscribe(MQTT_TOPIC, 0)

    def _on_subscribe(self, client, userdata, mid, granted_qos):
        self.get_logger().info('Subscribe topic: %s', MQTT_TOPIC)

    def _on_message(self, client, userdata, msg):
        try:
            self.get_logger().info('=== Received MQTT message from topic: %s ===', msg.topic)
            payload = msg.payload.decode('utf-8')
            self.get_logger().info('Raw payload: %s', payload)

            try:
                data = json.loads(payload)
                if isinstance(data, dict) and 'angle' in data:
                    angle_value = float(data['angle'])
                else:
                    angle_value = float(payload)
            except Exception:
                angle_value = float(payload)

            self.get_logger().info('Angle value: %d', int(angle_value))
            self._send_angle_to_can(angle_value)
        except ValueError as e:
            self.get_logger().error(
                'Error: Could not convert payload to float: %s (Error: %s)',
                payload, str(e))
        except Exception as e:
            self.get_logger().error('Error handle message MQTT: %s', str(e))

    def _send_angle_to_can(self, angle_value):
        try:
            angle_int = int(angle_value)
            if angle_int > 65535:
                angle_int = 65535
            elif angle_int < 0:
                angle_int = 0

            angle_bytes = bytearray([angle_int & 0xFF, (angle_int >> 8) & 0xFF])

            frame = bytearray()
            frame.append(0xAA)
            frame.append(0xC8)
            frame.append(CAN_ID & 0xFF)
            frame.append((CAN_ID >> 8) & 0xFF)
            frame.extend(angle_bytes)
            frame.extend([0x00] * 6)
            frame.append(0x55)

            frame_hex = ' '.join('{:02X}'.format(b) for b in frame)
            self.get_logger().info('CAN Frame to send (HEX): %s', frame_hex)

            ser = serial.Serial(CAN_PORT, CAN_BAUDRATE, timeout=1.0)
            time.sleep(0.1)
            bytes_written = ser.write(frame)
            ser.close()

            if bytes_written == len(frame):
                self.get_logger().info(
                    'Successfully sent %d bytes to CAN bus (ID: 0x%02X, Angle: %d)',
                    bytes_written, CAN_ID, angle_int)
            else:
                self.get_logger().warn(
                    'Warning: Only %d of %d bytes sent to CAN bus',
                    bytes_written, len(frame))
        except serial.SerialException as e:
            self.get_logger().error(
                'Serial Error: Could not open port %s. Error: %s', CAN_PORT, str(e))
        except Exception as e:
            self.get_logger().error('Error sending to CAN bus: %s', str(e))

    def _mqtt_loop(self):
        self.mqttc.loop(0.1)


def main(args=None):
    rclpy.init(args=args)
    node = MqttXoaySubscriber()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
