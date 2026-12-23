"""T8 nodes only. Gazebo (M2's world + robot + bridge) runs in a separate terminal.

  ros2 launch robot_behavior t8.launch.py task:=2
  ros2 launch robot_behavior t8.launch.py task:=2 odom_topic:=/odom require_lane:=false   # before EKF / lane_detector exist
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    params = os.path.join(get_package_share_directory('robot_behavior'), 'config', 't8_params.yaml')
    task = ParameterValue(LaunchConfiguration('task'), value_type=int)
    sim_time = ParameterValue(LaunchConfiguration('use_sim_time'), value_type=bool)
    odom = ParameterValue(LaunchConfiguration('odom_topic'), value_type=str)
    req_lane = ParameterValue(LaunchConfiguration('require_lane'), value_type=bool)

    return LaunchDescription([
        DeclareLaunchArgument('task', default_value='2'),
        DeclareLaunchArgument('use_sim_time', default_value='true'),
        DeclareLaunchArgument('odom_topic', default_value='/odometry/filtered'),
        DeclareLaunchArgument('require_lane', default_value='true'),

        Node(package='robot_perception', executable='obstacle_detector', output='screen',
             parameters=[params, {'use_sim_time': sim_time, 'odom_topic': odom}]),

        Node(package='robot_behavior', executable='mission_manager', output='screen',
             parameters=[params, {'task': task, 'use_sim_time': sim_time,
                                  'odom_topic': odom, 'require_lane': req_lane}]),
    ])
