import os
import sys
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, ExecuteProcess
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

def generate_launch_description():
    base=os.path.join(get_package_share_directory('robot_bringup'),'launch','real_base.launch.py')
    return LaunchDescription([
        DeclareLaunchArgument('dashboard',default_value='true'),
        ExecuteProcess(cmd=[sys.executable, os.path.join(get_package_share_directory('robot_bringup'),'dashboard','dashboard.py')], condition=IfCondition(LaunchConfiguration('dashboard')), output='screen'),
        DeclareLaunchArgument('port',default_value='/dev/ttyACM0'),
        DeclareLaunchArgument('speed',default_value='0.6'),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(base),launch_arguments={'port':LaunchConfiguration('port')}.items()),
        Node(package='robot_perception',executable='gstreamer_camera_node',output='screen'),
        Node(package='robot_perception',executable='obstacle_detector',output='screen'),
        Node(package='robot_perception',executable='task2',parameters=[{'speed':ParameterValue(LaunchConfiguration('speed'),value_type=float), 'center_offset_px':10.0, 'deadband_px':15.0, 'centering_enabled':False}],output='screen')])
