#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import json
import os

import paho.mqtt.client as mqtt
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from utils.msg import Waypoints

MQTT_HOST = os.environ.get("MQTT_HOST", "45.117.177.157")
MQTT_PORT = int(os.environ.get("MQTT_PORT", "1883"))
MQTT_KEEPALIVE_INTERVAL = 5
MQTT_USERNAME = os.environ.get("MQTT_USERNAME", "client")
MQTT_PASSWORD = os.environ.get("MQTT_PASSWORD", "viam1234")
MQTT_TOPIC = "robot/waypoints"


class MqttWaypointSubscriber(Node):
    def __init__(self):
        super().__init__('mqtt_waypoint_subscriber')
        qos = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub = self.create_publisher(Waypoints, 'waypoints', qos)
        self.get_logger().info('Waypoints publisher created (latched)')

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
            data = json.loads(payload)

            if isinstance(data, list):
                for point in data:
                    if 'x' in point and 'y' in point:
                        wp = Waypoints()
                        wp.direction_x = float(point['x'])
                        wp.direction_y = float(point['y'])
                        loc = point.get('location') or point.get('name') or ''
                        wp.location = str(loc) if loc else ''
                        self.pub.publish(wp)
                        self.get_logger().info(
                            '=== Published waypoint: x=%.2f, y=%.2f ===',
                            wp.direction_x, wp.direction_y)
            elif isinstance(data, dict) and 'x' in data and 'y' in data:
                wp = Waypoints()
                wp.direction_x = float(data['x'])
                wp.direction_y = float(data['y'])
                loc = data.get('location') or data.get('name') or ''
                wp.location = str(loc) if loc else ''
                self.pub.publish(wp)
                self.get_logger().info(
                    '=== Published waypoint: x=%.2f, y=%.2f ===',
                    wp.direction_x, wp.direction_y)
            else:
                self.get_logger().warn('Unvalid JSON data: %s', payload)
        except Exception as e:
            self.get_logger().error('Error handle message MQTT: %s', str(e))

    def _mqtt_loop(self):
        self.mqttc.loop(0.1)


def main(args=None):
    rclpy.init(args=args)
    node = MqttWaypointSubscriber()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
