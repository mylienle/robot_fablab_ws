#!/usr/bin/env python3
# -*- coding: utf-8 -*-
from mqtt_base import MQTTTemplate, get_topic
import sys

class TelemetryPublisher(MQTTTemplate):
    def __init__(self, host=None, port=None):
        super(TelemetryPublisher, self).__init__(host, port)
        self.topic = get_topic("telemetry")

    def publish_telemetry_once(self, imu=0, odom=0, send=0):
        message = {
            "imu": int(imu),
            "odom": int(odom),
            "send": int(send)
        }
        self.publish_and_exit(self.topic, message)

def main():
    if len(sys.argv) == 4:
        try:
            imu = int(sys.argv[1])
            odom = int(sys.argv[2])
            send = int(sys.argv[3])

            publisher = TelemetryPublisher()
            publisher.publish_telemetry_once(imu, odom, send)
        except ValueError:
            print("Error: All arguments must be integers")
            print("Usage: python3 telemetry_publisher.py <imu> <odom> <send>")
            sys.exit(1)
        except Exception as e:
            print("Error: {}".format(e))
            sys.exit(1)
    else:
        print("Usage: python2 telemetry_publisher.py <imu> <odom> <send>")
        sys.exit(1)

if __name__ == "__main__":
    main()
