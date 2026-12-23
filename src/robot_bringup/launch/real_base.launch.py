"""Real robot, low level only: hardware bridge + TF + wheel odometry + EKF.

  ros2 launch robot_bringup real_base.launch.py
  ros2 launch robot_bringup real_base.launch.py port:=/dev/ttyACM1
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    bringup = get_package_share_directory('robot_bringup')
    description = get_package_share_directory('robot_description')
    estimation = get_package_share_directory('robot_state_estimation')

    params = os.path.join(bringup, 'config', 'real_params.yaml')
    ekf_yaml = os.path.join(estimation, 'config', 'ekf.yaml')
    xacro_path = os.path.join(description, 'urdf', 'robot.urdf.xacro')

    robot_description = ParameterValue(Command(['xacro ', xacro_path]), value_type=str)
    port = ParameterValue(LaunchConfiguration('port'), value_type=str)

    return LaunchDescription([
        DeclareLaunchArgument('port', default_value='/dev/ttyACM0'),

        Node(package='robot_state_publisher', executable='robot_state_publisher',
             parameters=[{'robot_description': robot_description, 'use_sim_time': False}],
             output='screen'),

        Node(package='robot_hardware', executable='serial_bridge', name='serial_bridge',
             parameters=[params, {'port': port}], output='screen'),

        Node(package='robot_state_estimation', executable='wheel_odometry',
             name='wheel_odometry', parameters=[params], output='screen'),

        Node(package='robot_localization', executable='ekf_node', name='ekf_filter_node',
             parameters=[ekf_yaml, {'use_sim_time': False}], output='screen'),
    ])
