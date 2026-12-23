"""Bridge between the Arduino Mega (USB serial) and ROS 2.

Arduino -> Pi  :  T,dt,ticks_l,ticks_r,ax,ay,az,gx,gy,gz,range_m
Pi -> Arduino  :  V,v_left,v_right   (m/s)   and   S   (stop)

Publishes /joint_states, /imu/data_raw and /ultrasonic/front.
Subscribes /cmd_vel.
"""
import math
import time

import rclpy
import serial
from geometry_msgs.msg import Twist
from rclpy.node import Node
from sensor_msgs.msg import Imu, JointState, Range


class SerialBridge(Node):

    def __init__(self):
        super().__init__('serial_bridge')

        self.declare_parameter('port', '/dev/ttyACM0')
        self.declare_parameter('baud', 115200)
        self.declare_parameter('wheel_radius', 0.05)
        self.declare_parameter('wheel_separation', 0.32365)
        self.declare_parameter('ticks_per_rev', 600.0)
        self.declare_parameter('cmd_timeout_sec', 0.3)
        # same topic / frame names as the simulation
        self.declare_parameter('range_topic', '/ultrasonic/front')
        self.declare_parameter('range_frame', 'ultrasonic_Link')
        self.declare_parameter('imu_frame', 'imu_link')
        self.declare_parameter('range_min', 0.02)
        self.declare_parameter('range_max', 4.0)
        self.declare_parameter('range_fov', 0.2618)      # ~15 deg, HC-SR04
        # IMU
        self.declare_parameter('gyro_z_sign', 1.0)       # -1.0 if +z turns the wrong way
        self.declare_parameter('gyro_variance', 1.0e-4)  # (rad/s)^2
        self.declare_parameter('accel_variance', 0.04)   # (m/s^2)^2

        port = self.get_parameter('port').value
        baud = int(self.get_parameter('baud').value)
        self.wheel_radius = float(self.get_parameter('wheel_radius').value)
        self.wheel_separation = float(self.get_parameter('wheel_separation').value)
        self.ticks_per_rev = float(self.get_parameter('ticks_per_rev').value)
        self.cmd_timeout_sec = float(self.get_parameter('cmd_timeout_sec').value)
        self.range_frame = str(self.get_parameter('range_frame').value)
        self.imu_frame = str(self.get_parameter('imu_frame').value)
        self.range_min = float(self.get_parameter('range_min').value)
        self.range_max = float(self.get_parameter('range_max').value)
        self.range_fov = float(self.get_parameter('range_fov').value)
        self.gyro_z_sign = float(self.get_parameter('gyro_z_sign').value)
        self.gyro_var = float(self.get_parameter('gyro_variance').value)
        self.accel_var = float(self.get_parameter('accel_variance').value)
        range_topic = str(self.get_parameter('range_topic').value)

        self.ser = serial.Serial(port, baudrate=baud, timeout=0.05)
        time.sleep(2.0)                    # the Mega resets when the port opens
        self.ser.reset_input_buffer()
        self.rx_buf = bytearray()

        self.cmd_sub = self.create_subscription(Twist, '/cmd_vel', self.on_cmd_vel, 10)
        self.joint_pub = self.create_publisher(JointState, '/joint_states', 10)
        self.imu_pub = self.create_publisher(Imu, '/imu/data_raw', 10)
        self.range_pub = self.create_publisher(Range, range_topic, 10)

        self.last_cmd_time = self.get_clock().now()
        self.last_v_l = 0.0
        self.last_v_r = 0.0
        self.rx_count = 0
        self.prev_ticks = None
        self.last_rx_time = time.monotonic()

        self.create_timer(0.05, self.tx_loop)    # 20 Hz commands / watchdog
        self.create_timer(0.01, self.rx_loop)    # poll serial lines
        self.create_timer(1.0, self.link_check)

        self.get_logger().info(f'SerialBridge connected on {port} @ {baud}')

    # ------------------------------------------------------------ ROS -> Arduino
    def on_cmd_vel(self, msg: Twist):
        v = msg.linear.x
        w = msg.angular.z
        self.last_v_l = v - (w * self.wheel_separation) * 0.5
        self.last_v_r = v + (w * self.wheel_separation) * 0.5
        self.last_cmd_time = self.get_clock().now()
        self.get_logger().info(
            f'cmd_vel -> v_l={self.last_v_l:.3f}, v_r={self.last_v_r:.3f}',
            throttle_duration_sec=1.0,
        )

    def tx_loop(self):
        dt = (self.get_clock().now() - self.last_cmd_time).nanoseconds * 1e-9
        if dt > self.cmd_timeout_sec:
            v_l, v_r = 0.0, 0.0
        else:
            v_l, v_r = self.last_v_l, self.last_v_r

        line = f'V,{v_l:.3f},{v_r:.3f}\n'.encode('ascii')
        try:
            self.ser.write(line)
        except serial.SerialException as e:
            self.get_logger().warn(f'Serial write failed: {e}')

    # ------------------------------------------------------------ Arduino -> ROS
    def rx_loop(self):
        try:
            chunk = self.ser.read(self.ser.in_waiting or 1)
        except serial.SerialException:
            return

        if not chunk:
            return

        self.rx_buf.extend(chunk)
        while b'\n' in self.rx_buf:
            raw_line, _, rest = self.rx_buf.partition(b'\n')
            self.rx_buf = bytearray(rest)
            self.handle_line(raw_line.decode('ascii', errors='ignore').strip())

    def handle_line(self, raw):
        if not raw.startswith('T,'):
            return
        parts = raw.split(',')
        if len(parts) != 11:
            return
        try:
            dt = float(parts[1])
            ticks_l = int(parts[2])
            ticks_r = int(parts[3])
            ax, ay, az = float(parts[4]), float(parts[5]), float(parts[6])
            gx, gy, gz = float(parts[7]), float(parts[8]), float(parts[9])
            range_m = float(parts[10])
        except ValueError:
            return

        self.last_rx_time = time.monotonic()
        now = self.get_clock().now().to_msg()

        # ---- wheels: position [rad] and velocity [rad/s] (dt comes from the Arduino clock)
        rad_per_tick = 2.0 * math.pi / self.ticks_per_rev
        pos_l = ticks_l * rad_per_tick
        pos_r = ticks_r * rad_per_tick
        vel_l = vel_r = 0.0
        if self.prev_ticks is not None and dt > 1.0e-3:
            vel_l = (ticks_l - self.prev_ticks[0]) * rad_per_tick / dt
            vel_r = (ticks_r - self.prev_ticks[1]) * rad_per_tick / dt
        self.prev_ticks = (ticks_l, ticks_r)

        js = JointState()
        js.header.stamp = now
        js.name = ['left_wheel_joint', 'right_wheel_joint']
        js.position = [pos_l, pos_r]
        js.velocity = [vel_l, vel_r]
        self.joint_pub.publish(js)

        # ---- IMU (no orientation: the EKF only uses the gyro z rate)
        imu = Imu()
        imu.header.stamp = now
        imu.header.frame_id = self.imu_frame
        imu.orientation_covariance[0] = -1.0
        imu.linear_acceleration.x = ax
        imu.linear_acceleration.y = ay
        imu.linear_acceleration.z = az
        imu.angular_velocity.x = gx
        imu.angular_velocity.y = gy
        imu.angular_velocity.z = gz * self.gyro_z_sign
        for i in (0, 4, 8):
            imu.angular_velocity_covariance[i] = self.gyro_var
            imu.linear_acceleration_covariance[i] = self.accel_var
        self.imu_pub.publish(imu)

        # ---- ultrasonic: no echo means nothing in range -> report "far", like the simulation.
        # Publishing every cycle matters: the controller stops if /obstacle/info goes silent.
        rng = Range()
        rng.header.stamp = now
        rng.header.frame_id = self.range_frame
        rng.radiation_type = Range.ULTRASOUND
        rng.field_of_view = self.range_fov
        rng.min_range = self.range_min
        rng.max_range = self.range_max
        if range_m < 0.0 or range_m > self.range_max:
            rng.range = self.range_max
        else:
            rng.range = max(range_m, self.range_min)
        self.range_pub.publish(rng)

        self.rx_count += 1
        if self.rx_count == 1 or self.rx_count % 100 == 0:
            self.get_logger().info(
                f'RX #{self.rx_count}: ticks=({ticks_l},{ticks_r}) range={range_m:.2f}')

    def link_check(self):
        if time.monotonic() - self.last_rx_time > 1.0:
            self.get_logger().warn('no telemetry from the Arduino for > 1 s',
                                   throttle_duration_sec=5.0)

    def destroy_node(self):
        try:
            self.ser.write(b'S\n')
            self.ser.close()
        except Exception:
            pass
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = SerialBridge()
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
