"""Exercise the real callbacks without starting DDS or driving a robot."""
from types import SimpleNamespace
from unittest.mock import Mock

import pytest
from nav_msgs.msg import Odometry
from robot_interfaces.msg import LaneInfo, ObstacleInfo

from robot_control.task2_controller import Controller, propagate, steering


def controller():
    node = SimpleNamespace(now=lambda: 3.0, pub=Mock(), task=2, cruise=0.35,
                           state='FOLLOW_LEFT', speed=0.25, target=0.0,
                           reference=None, times={'target': 3.0, 'state': 3.0})
    node.stamp = lambda name, msg: Controller.stamp(node, name, msg)
    node.stop_robot = lambda: Controller.stop_robot(node)
    lane = LaneInfo(confidence=0.95, left_line_found=True, right_line_found=True,
                    lateral_offset=0.01, heading_error=-0.01, lane_width=0.40)
    odom = Odometry()
    obstacle = ObstacleInfo(distance=4.0)
    for msg, callback in [(odom, Controller.on_odom), (lane, Controller.on_lane),
                          (obstacle, Controller.on_obstacle)]:
        msg.header.stamp.sec = 3
        callback(node, msg)
    return node


def command(node):
    Controller.control(node)
    msg = node.pub.publish.call_args.args[0]
    return msg.linear.x, msg.angular.z


@pytest.mark.parametrize('name', ['lane', 'obstacle', 'odom', 'target', 'state'])
def test_watchdog(name):
    node = controller()
    assert command(node)[0] > 0
    node.times[name] -= 0.26
    assert command(node) == (0, 0)


@pytest.mark.parametrize('state', ['FOLLOW_LEFT', 'CHANGE_TO_RIGHT'])
def test_invalid_and_emergency_stop(state):
    node = controller()
    node.state = state
    node.lane.confidence = 0.0
    assert command(node) == (0, 0)
    node.lane.confidence = 0.95
    node.obstacle.detected = True
    node.obstacle.distance = 0.04
    assert command(node) == (0, 0)
    node.obstacle.distance = 4.0
    node.lane.heading_error = float('nan')
    assert command(node) == (0, 0)


def test_bounded_terminal_estimate():
    node = controller()
    node.lane = LaneInfo()
    assert command(node) == (0, 0)
    node.state = 'APPROACH_FINISH'
    assert command(node)[0] > 0
    node.pose = (0.9, 0., 0.)
    assert command(node) == (0, 0)
    assert propagate(((0., 0., 0.), 0., 0.), (0., 0.01, -0.02))[:2] == (0.01, 0.02)


def test_feedback_sign_and_speed():
    v, omega = steering(-0.01, -0.05, 0.52, False, False)
    assert omega < 0 and v < 0.52
    assert steering(0.0, 0.05, 0.52, False, False)[1] > 0
    assert steering(0.0, 0.0, 0.52, False, True)[0] <= 0.22
