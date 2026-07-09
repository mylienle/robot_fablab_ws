#!/usr/bin/env python3
# -*- coding: utf-8 -*-
import sys
import signal
from mqtt_base import MQTTTemplate, get_topic

def signal_handler(sig, frame):
    sys.exit(0)

signal.signal(signal.SIGINT, signal_handler)
signal.signal(signal.SIGTERM, signal_handler)

class ArrivedPublisher(MQTTTemplate):
    def __init__(self):
        MQTTTemplate.__init__(self)
        self.topic = get_topic("arrival")

    def publish_arrived(self):
        self.publish_and_exit(self.topic, "true", delay=0.05)

def main():
    try:
        pub = ArrivedPublisher()
        pub.publish_arrived()
        return 0
    except Exception as e:
        print("Error: {}".format(e))
        return 1

if __name__ == "__main__":
    sys.exit(main())
