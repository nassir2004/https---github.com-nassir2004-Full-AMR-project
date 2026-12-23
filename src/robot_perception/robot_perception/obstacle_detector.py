import math
import json
import time
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Range
from std_msgs.msg import String

from .obstacle_detection_logic import Detection

class Detector(Node):
    def __init__(self):
        super().__init__('obstacle_detector'); self.logic=Detection(); self.config_age=-1e9
        self.pub=self.create_publisher(String,'/ultrasonic/obstacle_status',10)
        self.create_subscription(String,'/ultrasonic/detection_config',self.config,10)
        self.create_subscription(Range,'/ultrasonic/front',self.sample,qos_profile_sensor_data)
        self.create_timer(.05,self.tick)
    def config(self,msg):
        self.logic.configure(json.loads(msg.data)); self.config_age=time.monotonic()
    def sample(self,msg):
        h=msg.header.stamp; self.logic.sample(h.sec*1000000000+h.nanosec,msg.range,msg.min_range,msg.max_range,time.monotonic())
    def tick(self):
        now=time.monotonic(); s=self.logic.status(now)
        if now-self.config_age>.5: s.update(fresh=False,detected=False,reason='controller_config_stale')
        self.pub.publish(String(data=json.dumps(s)))
def main():
    rclpy.init(); node=Detector()
    try:rclpy.spin(node)
    except KeyboardInterrupt:pass
    finally:node.destroy_node(); rclpy.try_shutdown()
