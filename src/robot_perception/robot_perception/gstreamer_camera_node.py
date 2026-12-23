"""Publish Raspberry Pi CSI frames using the OV5647 pipeline tested on the Pi."""

import cv2
import rclpy
from cv_bridge import CvBridge
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Image

PIPELINE = (
    'libcamerasrc ! video/x-raw,width=800,height=600,format=BGRx ! '
    'videorate drop-only=true ! video/x-raw,framerate=10/1 ! '
    'videoconvert ! video/x-raw,format=BGR ! '
    'appsink drop=true max-buffers=1 sync=false'
)


class GStreamerCamera(Node):
    def __init__(self):
        super().__init__('gstreamer_camera')
        self.pipeline = self.declare_parameter('pipeline', PIPELINE).value
        self.frame_id = self.declare_parameter('frame_id', 'camera_optical_frame').value
        self.bridge = CvBridge()
        self.pub = self.create_publisher(
            Image,
            '/camera/image_raw',
            QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT),
        )
        self.capture = None
        self.timer = self.create_timer(0.01, self.tick)

    def tick(self):
        if self.capture is None:
            self.capture = cv2.VideoCapture(self.pipeline, cv2.CAP_GSTREAMER)
            if not self.capture.isOpened():
                self.release()
                raise RuntimeError(
                    'Cannot open CSI. Check OpenCV GStreamer support, '
                    'gst-inspect-1.0 libcamerasrc and camera ownership.'
                )
            self.get_logger().info('GStreamer opened, publishing /camera/image_raw')
        ok, frame = self.capture.read()
        if not ok or frame is None or frame.shape != (600, 800, 3) or frame.dtype.name != "uint8":
            self.release()
            raise RuntimeError('Camera stream lost. No cached frames will be published.')
        stamp = self.get_clock().now().to_msg()
        image = self.bridge.cv2_to_imgmsg(frame, encoding='bgr8')
        image.header.stamp = stamp
        image.header.frame_id = self.frame_id
        self.pub.publish(image)

    def release(self):
        if self.capture is not None:
            self.capture.release()
            self.capture = None


def main(args=None):
    rclpy.init(args=args)
    node = GStreamerCamera()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.release()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
