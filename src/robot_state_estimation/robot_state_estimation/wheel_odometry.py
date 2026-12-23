"""wheel_odometry: /joint_states (wheel angles) -> /odom/wheel (nav_msgs/Odometry).

The pose is integrated from the wheel angle differences (independent of message timing).
The twist comes from the wheel velocities that serial_bridge computes with the Arduino clock.
The EKF (robot_localization) fuses this with the gyro and publishes /odometry/filtered and
the odom -> base_link transform, so this node does not publish TF unless publish_tf is true.
"""
import math

import rclpy
from geometry_msgs.msg import TransformStamped
from nav_msgs.msg import Odometry
from rclpy.node import Node
from sensor_msgs.msg import JointState
from tf2_ros import TransformBroadcaster

from .odometry_math import body_velocity, integrate

BIG = 1.0e6   # "not measured"


class WheelOdometry(Node):

    def __init__(self):
        super().__init__('wheel_odometry')
        self.declare_parameter('wheel_radius', 0.05)
        self.declare_parameter('wheel_separation', 0.32365)
        self.declare_parameter('left_joint', 'left_wheel_joint')
        self.declare_parameter('right_joint', 'right_wheel_joint')
        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('base_frame', 'base_link')
        self.declare_parameter('publish_tf', False)
        self.declare_parameter('max_step_rad', 3.0)       # bigger jump = Arduino reset, skip it
        self.declare_parameter('var_vx', 1.0e-3)          # (m/s)^2
        self.declare_parameter('var_vyaw', 1.0e-2)        # (rad/s)^2
        self.declare_parameter('var_pose_xy', 1.0e-3)
        self.declare_parameter('var_pose_yaw', 1.0e-2)

        p = self.get_parameter
        self.r = float(p('wheel_radius').value)
        self.L = float(p('wheel_separation').value)
        self.left_joint = str(p('left_joint').value)
        self.right_joint = str(p('right_joint').value)
        self.odom_frame = str(p('odom_frame').value)
        self.base_frame = str(p('base_frame').value)
        self.publish_tf = bool(p('publish_tf').value)
        self.max_step = float(p('max_step_rad').value)
        self.var_vx = float(p('var_vx').value)
        self.var_vyaw = float(p('var_vyaw').value)
        self.var_xy = float(p('var_pose_xy').value)
        self.var_yaw = float(p('var_pose_yaw').value)

        self.x = self.y = self.yaw = 0.0
        self.prev = None          # (pos_l, pos_r, stamp_sec)

        self.pub = self.create_publisher(Odometry, '/odom/wheel', 10)
        self.tf = TransformBroadcaster(self) if self.publish_tf else None
        self.create_subscription(JointState, '/joint_states', self.on_joints, 10)
        self.get_logger().info(f'wheel_odometry up: r={self.r} m, L={self.L} m')

    def on_joints(self, msg):
        try:
            il = msg.name.index(self.left_joint)
            ir = msg.name.index(self.right_joint)
        except ValueError:
            return
        pos_l, pos_r = msg.position[il], msg.position[ir]
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9

        if self.prev is None:
            self.prev = (pos_l, pos_r, stamp)
            return
        dl, dr = pos_l - self.prev[0], pos_r - self.prev[1]
        dt = stamp - self.prev[2]
        self.prev = (pos_l, pos_r, stamp)
        if abs(dl) > self.max_step or abs(dr) > self.max_step:
            self.get_logger().warn('wheel angle jumped (Arduino reset?) - skipping this step')
            return

        self.x, self.y, self.yaw = integrate(self.x, self.y, self.yaw, dl, dr, self.r, self.L)

        if len(msg.velocity) > max(il, ir):
            wl, wr = msg.velocity[il], msg.velocity[ir]
        elif dt > 1.0e-3:
            wl, wr = dl / dt, dr / dt
        else:
            wl = wr = 0.0
        v, w = body_velocity(wl, wr, self.r, self.L)
        self.publish(msg.header.stamp, v, w)

    def publish(self, stamp, v, w):
        od = Odometry()
        od.header.stamp = stamp
        od.header.frame_id = self.odom_frame
        od.child_frame_id = self.base_frame
        od.pose.pose.position.x = self.x
        od.pose.pose.position.y = self.y
        od.pose.pose.orientation.z = math.sin(0.5 * self.yaw)
        od.pose.pose.orientation.w = math.cos(0.5 * self.yaw)
        od.twist.twist.linear.x = v
        od.twist.twist.angular.z = w

        pc = od.pose.covariance
        pc[0], pc[7], pc[14] = self.var_xy, self.var_xy, BIG
        pc[21], pc[28], pc[35] = BIG, BIG, self.var_yaw
        tc = od.twist.covariance
        tc[0], tc[7], tc[14] = self.var_vx, 1.0e-6, BIG     # vy ~ 0 for a diff drive
        tc[21], tc[28], tc[35] = BIG, BIG, self.var_vyaw
        self.pub.publish(od)

        if self.tf is not None:
            t = TransformStamped()
            t.header = od.header
            t.child_frame_id = self.base_frame
            t.transform.translation.x = self.x
            t.transform.translation.y = self.y
            t.transform.rotation = od.pose.pose.orientation
            self.tf.sendTransform(t)


def main(args=None):
    rclpy.init(args=args)
    node = WheelOdometry()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
