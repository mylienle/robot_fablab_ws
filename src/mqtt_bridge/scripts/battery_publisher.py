#!/usr/bin/env python2
import sys
from mqtt_base import MQTTTemplate, get_topic

class BatteryPublisher(MQTTTemplate):
    def __init__(self):
        MQTTTemplate.__init__(self)
        self.topic = get_topic("battery")

    def on_connect_callback(self, client, userdata, flags, rc):
        client.publish(self.topic, self.message)
        print("Published battery data: {}".format(self.message))
        client.disconnect()

    def publish_battery(self, battery_level):
        self.message = str(battery_level)
        self.publish_and_exit(self.topic, str(battery_level))

if __name__ == "__main__":
    battery_level = sys.argv[1] if len(sys.argv) > 1 else "99"
    publisher = BatteryPublisher()
    publisher.publish_battery(battery_level)
