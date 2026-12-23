import math

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import Float32, String
from nav_msgs.msg import Odometry
from robot_interfaces.msg import LaneInfo, ObstacleInfo

FOLLOW_STATES = ('FOLLOW', 'FOLLOW_RIGHT', 'FOLLOW_LEFT', 'FOLLOW_RIGHT_FINAL')


class MissionManager(Node):
    def __init__(self):
        super().__init__('mission_manager')
        p = lambda n, d: self.declare_parameter(n, d).value
        self.task = int(p('task', 2))
        self.W = float(p('lane_width', 0.40))
        self.L = float(p('change_length', 0.85))
        self.trigger_dist = float(p('trigger_distance', 1.15))
        self.finish = float(p('finish_distance', 10.3))
        self.start_delay = float(p('start_delay', 0.1))
        self.min_conf = float(p('min_confidence', 0.5))
        self.rearm = float(p('rearm_distance', 0.4))
        self.max_extra = float(p('max_extra_distance', 1.10))
        self.estop_dist = float(p('emergency_distance', 0.08))
        rate = float(p('rate_hz', 30.0))
        self.odom_topic = str(p('odom_topic', '/odometry/filtered'))
        self.require_lane = bool(p('require_lane', True))

        self.state = 'WAIT_START'
        self.resume_state = 'FOLLOW_RIGHT'
        self.odometer = 0.0
        self.last_xy = None
        self.have_odom = False
        self.lane_ok = False
        self.last_offset = 0.0
        self.last_heading = 0.0
        self.ready_since = None
        self.obstacle_detected = False
        self.obstacle_dist = math.inf
        self.state_odom = 0.0
        self.dir = 0
        self.bar_goal = None
        self.bar_time = -math.inf
        self.create_subscription(Float32, '/lane/finish_distance', self.on_finish, 1)

        self.create_subscription(ObstacleInfo, '/obstacle/info', self.on_obstacle, 10)
        self.create_subscription(LaneInfo, '/lane/info', self.on_lane, qos_profile_sensor_data)
        self.create_subscription(Odometry, self.odom_topic, self.on_odom, qos_profile_sensor_data)
        self.pub_target = self.create_publisher(Float32, '/mission/target_offset', 10)
        self.pub_state = self.create_publisher(String, '/mission/state', 10)
        self.create_timer(1.0 / rate, self.step)
        self.get_logger().info(f'mission_manager up: task {self.task}')

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def set_state(self, s):
        if s != self.state:
            self.get_logger().info(f'[{self.odometer:5.2f} m] {self.state} -> {s}')
            self.state = s
            self.state_odom = self.odometer

    def start_change(self, d):
        self.dir = d
        self.get_logger().info(f'obstacle at {self.obstacle_dist:.2f} m -> change '
                               f'{"LEFT" if d > 0 else "RIGHT"}')
        self.set_state('CHANGE_TO_LEFT' if d > 0 else 'CHANGE_TO_RIGHT')

    def on_odom(self, m):
        pos = m.pose.pose.position
        if not math.isfinite(pos.x) or not math.isfinite(pos.y):
            self.have_odom = False
            return
        if self.last_xy is not None and self.state != 'WAIT_START':
            self.odometer += math.hypot(pos.x - self.last_xy[0], pos.y - self.last_xy[1])
        self.last_xy = (pos.x, pos.y)
        self.have_odom = True

    def on_finish(self, m):
        # Confirm the transverse marker twice near the end of the route.
        # Wheel distance includes the extra path length of lane changes.
        if (self.state not in ('FOLLOW', 'FOLLOW_RIGHT_FINAL')
                or self.odometer < self.finish - 1.5 or not self.lane_ok
                or abs(self.last_offset) > 0.018 or abs(self.last_heading) > 0.05
                or not 0.58 < m.data < 0.90):
            return
        goal = self.odometer + m.data + 0.08
        now = self.now()
        if (self.bar_goal is not None and now - self.bar_time < 0.15
                and abs(goal - self.bar_goal) < 0.045):
            self.finish = goal
            self.set_state('APPROACH_FINISH')
        self.bar_goal = goal
        self.bar_time = now

    def on_obstacle(self, m):
        self.obstacle_detected = bool(m.detected)
        self.obstacle_dist = m.distance if m.detected else math.inf

    def on_lane(self, m):
        good = (self.min_conf <= m.confidence <= 1.0
                and (m.left_line_found or m.right_line_found)
                and math.isfinite(m.lateral_offset) and math.isfinite(m.heading_error))
        self.lane_ok = good
        if good:
            self.last_offset = m.lateral_offset
            self.last_heading = m.heading_error

    def step(self):
        s = self.state

        if s == 'WAIT_START':
            ready = self.have_odom and (self.lane_ok or not self.require_lane)
            t = self.now()
            if not ready:
                self.ready_since = None
            elif self.ready_since is None:
                self.ready_since = t
            elif t - self.ready_since >= self.start_delay:
                self.odometer = 0.0
                self.set_state('FOLLOW_RIGHT' if self.task == 2 else 'FOLLOW')

        elif s != 'FINISHED':
            if self.odometer >= self.finish:
                self.set_state('FINISHED')

            elif s == 'EMERGENCY_STOP':
                if self.obstacle_dist > 2.0 * self.estop_dist:
                    self.set_state(self.resume_state)

            elif s in FOLLOW_STATES:
                armed = (self.odometer - self.state_odom) >= self.rearm
                trigger_now = self.obstacle_detected and (self.obstacle_dist <= self.trigger_dist)
                if self.task == 2 and s in ('FOLLOW_RIGHT', 'FOLLOW_LEFT') \
                        and armed and trigger_now:
                    self.start_change(+1 if s == 'FOLLOW_RIGHT' else -1)
                elif self.obstacle_dist < self.estop_dist:
                    self.resume_state = s
                    self.set_state('EMERGENCY_STOP')

            elif s in ('CHANGE_TO_LEFT', 'CHANGE_TO_RIGHT'):
                travelled = self.odometer - self.state_odom
                centered = (
                    self.lane_ok
                    and abs(self.last_offset) < 0.025
                    and abs(self.last_heading) < 0.08
                )
                if travelled >= self.L and centered:
                    self.set_state('FOLLOW_LEFT' if self.dir > 0 else 'FOLLOW_RIGHT_FINAL')
                elif travelled >= self.L + self.max_extra:
                    self.set_state('CHANGE_FAILED')

        self.pub_target.publish(Float32(data=0.0))
        self.pub_state.publish(String(data=self.state))


def main(args=None):
    rclpy.init(args=args)
    node = MissionManager()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
