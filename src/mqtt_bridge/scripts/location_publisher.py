#!/usr/bin/env python2
# -*- coding: utf-8 -*-
import sys
import signal
from mqtt_base import MQTTTemplate, get_topic

def signal_handler(sig, frame):
    sys.exit(0)

signal.signal(signal.SIGINT, signal_handler)
signal.signal(signal.SIGTERM, signal_handler)

class LocationPublisherOnce(MQTTTemplate):
    def __init__(self):
        MQTTTemplate.__init__(self)
        self.topic = get_topic("location")

    def publish_location(self, x, y, theta):
        location_data = {
            "x": x,
            "y": y,
            "theta": theta
        }
        self.publish_and_exit(self.topic, location_data, delay=0.05)

def main():
    if len(sys.argv) < 4:
        print("Usage: python2 location_publisher.py <x> <y> <theta>")
        return 1

    try:
        x = float(sys.argv[1])
        y = float(sys.argv[2])
        theta = float(sys.argv[3])

        publisher = LocationPublisherOnce()
        publisher.publish_location(x, y, theta)
        return 0
    except Exception as e:
        print("Error: {}".format(e))
        return 1

if __name__ == "__main__":
    sys.exit(main())
