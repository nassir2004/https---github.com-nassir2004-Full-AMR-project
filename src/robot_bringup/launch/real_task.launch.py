"""Real robot: base + camera + perception + mission + controller.

  ros2 launch robot_bringup real_task.launch.py task:=1 camera:=csi
  ros2 launch robot_bringup real_task.launch.py task:=2 camera:=usb video_device:=/dev/video0
  ros2 launch robot_bringup real_task.launch.py task:=2 camera:=none   # image from another source
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    bringup = get_package_share_directory('robot_bringup')
    behavior = get_package_share_directory('robot_behavior')
    params = os.path.join(bringup, 'config', 'real_task_params.yaml')

    camera = LaunchConfiguration('camera')
    is_csi = IfCondition(PythonExpression(["'", camera, "' == 'csi'"]))
    is_usb = IfCondition(PythonExpression(["'", camera, "' == 'usb'"]))

    base = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(bringup, 'launch', 'real_base.launch.py')),
        launch_arguments={'port': LaunchConfiguration('port')}.items())

    # Raspberry Pi camera (CSI, libcamera): sudo apt install ros-jazzy-camera-ros
    csi_camera = Node(
        package='camera_ros', executable='camera_node', name='camera',
        parameters=[{'width': 320, 'height': 240}],
        condition=is_csi, output='screen')

    # USB camera: sudo apt install ros-jazzy-v4l2-camera
    usb_camera = Node(
        package='v4l2_camera', executable='v4l2_camera_node', name='camera',
        parameters=[{
            'video_device': ParameterValue(LaunchConfiguration('video_device'), value_type=str),
            'image_size': [320, 240],
            'output_encoding': 'bgr8',
        }],
        remappings=[('image_raw', '/camera/image_raw'),
                    ('camera_info', '/camera/camera_info')],
        condition=is_usb, output='screen')

    lane_detector = Node(
        package='robot_perception', executable='lane_detector',
        parameters=[params], output='screen')

    mission = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(behavior, 'launch', 't8.launch.py')),
        launch_arguments={
            'task': LaunchConfiguration('task'),
            'use_sim_time': 'false',
            'odom_topic': '/odometry/filtered',
            'require_lane': 'true',
        }.items())

    controller = Node(
        package='robot_control', executable='task2_controller',
        parameters=[params], output='screen')

    return LaunchDescription([
        DeclareLaunchArgument('task', default_value='2'),
        DeclareLaunchArgument('camera', default_value='csi',
                              description='csi | usb | none'),
        DeclareLaunchArgument('video_device', default_value='/dev/video0'),
        DeclareLaunchArgument('port', default_value='/dev/ttyACM0'),
        base,
        csi_camera,
        usb_camera,
        lane_detector,
        # keep the robot still while the Arduino calibrates the gyro
        TimerAction(period=6.0, actions=[mission]),
        TimerAction(period=8.0, actions=[controller]),
    ])
