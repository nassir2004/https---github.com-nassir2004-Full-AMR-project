#!/usr/bin/env python3
import math
import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import LaserScan, Range


class LidarToRangeNode(Node):
    def __init__(self):
        super().__init__('lidar_to_range')

        self.declare_parameter('scan_topic', '/ultrasonic/scan')
        self.declare_parameter('range_topic', '/ultrasonic/front')
        self.declare_parameter('frame_id', 'ultrasonic_link')
        self.declare_parameter('field_of_view', 0.244346)  # ~14 deg (+/- 7 deg)

        scan_topic = self.get_parameter('scan_topic').get_parameter_value().string_value
        range_topic = self.get_parameter('range_topic').get_parameter_value().string_value
        self.frame_id = self.get_parameter('frame_id').get_parameter_value().string_value
        self.fov = self.get_parameter('field_of_view').get_parameter_value().double_value

        self.sub = self.create_subscription(LaserScan, scan_topic, self.scan_callback, 10)
        self.pub = self.create_publisher(Range, range_topic, 10)

    def scan_callback(self, msg: LaserScan):
        valid_ranges = [
            r for r in msg.ranges
            if not math.isnan(r) and not math.isinf(r) and msg.range_min <= r <= msg.range_max
        ]

        out = Range()
        out.header.stamp = msg.header.stamp
        out.header.frame_id = self.frame_id if self.frame_id else msg.header.frame_id
        out.radiation_type = Range.ULTRASOUND
        out.field_of_view = float(self.fov)
        out.min_range = float(msg.range_min)
        out.max_range = float(msg.range_max)

        if valid_ranges:
            out.range = float(min(valid_ranges))
        elif any(r == math.inf for r in msg.ranges):
            out.range = float(msg.range_max)
        else:
            # Missing/corrupt scans must age out of the controller watchdog.
            return

        self.pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = LidarToRangeNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
