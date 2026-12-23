import time
import math
import rclpy

from rcl_interfaces.msg import SetParametersResult
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Imu
from std_msgs.msg import Float32, String
from robot_interfaces.msg import LaneInfo, ObstacleInfo


class Controller(Node):

    def __init__(self):
        super().__init__('task2_controller')

        # Tunable parameters. The defaults reproduce the simulation behaviour,
        # the real robot overrides them in real_task_params.yaml.
        def p(name, default):
            return self.declare_parameter(name, default).value

        self.max_speed = float(p('max_speed', 2.0))                    # m/s, clear lane
        self.change_factor = float(p('change_speed_factor', 0.8))      # x max_speed, lane change
        self.recovery_factor = float(p('recovery_speed_factor', 0.625))  # x max_speed, lane lost
        self.k_lateral = float(p('k_lateral', 3.0))                    # rad/s per m of lateral error
        self.k_heading = float(p('k_heading', 2.0))                    # rad/s per rad of heading error
        self.max_angular = float(p('max_angular', 0.5))                # rad/s
        self.recovery_max_angular = float(p('recovery_max_angular', 0.2))
        self.curve_slowdown = float(p('curve_slowdown', 2.0))          # speed /= 1 + this * |w|
        self.stop_distance = float(p('stop_distance', 0.20))           # m
        self.k_gyro = float(p('k_gyro', 0.0))                          # IMU yaw-rate loop, 0 = off
        self.imu_topic = str(p('imu_topic', '/imu/data_raw'))

        # live tuning:  ros2 param set /task2_controller max_speed 0.3   (write numbers with a dot)
        self._live = {
            'max_speed': 'max_speed', 'change_speed_factor': 'change_factor',
            'recovery_speed_factor': 'recovery_factor', 'k_lateral': 'k_lateral',
            'k_heading': 'k_heading', 'max_angular': 'max_angular',
            'recovery_max_angular': 'recovery_max_angular',
            'curve_slowdown': 'curve_slowdown', 'stop_distance': 'stop_distance',
            'k_gyro': 'k_gyro',
        }
        self.add_on_set_parameters_callback(self.on_params)

        self.lane = None
        self.lane_time = 0.0

        self.last_valid_lane = None
        self.last_valid_time = 0.0

        self.obstacle_time = 0.0
        self.distance = math.inf

        self.yaw_rate = 0.0
        self.imu_time = 0.0

        self.target = 0.0
        self.state = 'WAIT_START'
        self.state_time = 0.0

        self.create_subscription(
            LaneInfo, '/lane/info',
            self.on_lane, qos_profile_sensor_data)

        self.create_subscription(
            ObstacleInfo, '/obstacle/info',
            self.on_obstacle, 10)

        self.create_subscription(
            Float32, '/mission/target_offset',
            self.on_target, 10)

        self.create_subscription(
            String, '/mission/state',
            self.on_state, 10)

        self.create_subscription(
            Imu, self.imu_topic,
            self.on_imu, qos_profile_sensor_data)

        self.pub = self.create_publisher(
            Twist, '/cmd_vel', 10)

        self.create_timer(0.05, self.control)

        self.get_logger().info(
            f'Task 2 Controller V2 Started (max_speed={self.max_speed} m/s, '
            f'k_lateral={self.k_lateral}, k_heading={self.k_heading}, '
            f'k_gyro={self.k_gyro})')

    def on_params(self, params):
        for prm in params:
            if prm.name in self._live:
                setattr(self, self._live[prm.name], float(prm.value))
        return SetParametersResult(successful=True)

    def on_lane(self, msg):

        self.lane = msg
        self.lane_time = time.monotonic()

        if (
            msg.confidence >= 0.5
            and (msg.left_line_found or msg.right_line_found)
            and math.isfinite(msg.lateral_offset)
            and math.isfinite(msg.heading_error)
        ):
            self.last_valid_lane = msg
            self.last_valid_time = self.lane_time

    def on_obstacle(self, msg):

        self.obstacle_time = time.monotonic()
        self.distance = msg.distance

    def on_target(self, msg):
        self.target = msg.data

    def on_state(self, msg):
        self.state = msg.data
        self.state_time = time.monotonic()

    def on_imu(self, msg):
        self.yaw_rate = msg.angular_velocity.z
        self.imu_time = time.monotonic()

    def control(self):

        cmd = Twist()
        now = time.monotonic()

        changing = self.state.startswith('CHANGE')

        active = (
            self.state.startswith('FOLLOW')
            or changing
        )

        if (
            not active
            or self.lane is None
            or now - self.lane_time > 1.0
            or now - self.obstacle_time > 1.0
            or now - self.state_time > 1.0
            or not math.isfinite(self.distance)
            or self.distance < self.stop_distance
        ):
            self.pub.publish(cmd)
            return

        lane = self.lane
        recovery = False

        valid = (
            lane.confidence >= 0.5
            and (lane.left_line_found or lane.right_line_found)
        )

        if not valid:

            if (
                changing
                and self.last_valid_lane is not None
                and now - self.last_valid_time < 1.5
            ):
                lane = self.last_valid_lane
                recovery = True

            else:
                self.pub.publish(cmd)
                return

        error = self.target - lane.lateral_offset
        heading = lane.heading_error

        if (
            not math.isfinite(error)
            or not math.isfinite(heading)
        ):
            self.pub.publish(cmd)
            return

        angular = self.k_lateral * error + self.k_heading * heading

        angular = max(-self.max_angular, min(self.max_angular, angular))

        # Heading stabilisation with the IMU: add a correction proportional to the
        # difference between the commanded and the measured yaw rate (slip, drift).
        if self.k_gyro > 0.0 and now - self.imu_time < 0.5:
            angular += self.k_gyro * (angular - self.yaw_rate)
            angular = max(-self.max_angular, min(self.max_angular, angular))

        speed = self.max_speed

        if changing:
            speed = self.max_speed * self.change_factor

        if recovery:
            speed = self.max_speed * self.recovery_factor
            angular = max(-self.recovery_max_angular,
                          min(self.recovery_max_angular, angular))

        speed /= 1.0 + self.curve_slowdown * abs(angular)

        cmd.linear.x = speed
        cmd.angular.z = angular

        self.pub.publish(cmd)


def main():

    rclpy.init()
    node = Controller()

    try:
        rclpy.spin(node)

    except KeyboardInterrupt:
        pass

    finally:
        if rclpy.ok():
            node.pub.publish(Twist())

        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
