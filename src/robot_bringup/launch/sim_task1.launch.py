import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    SetEnvironmentVariable,
    TimerAction,
)
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, IfElseSubstitution, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    gazebo_share = get_package_share_directory('robot_gazebo')
    description_share = get_package_share_directory('robot_description')
    ros_gz_sim_share = get_package_share_directory('ros_gz_sim')
    behavior_share = get_package_share_directory('robot_behavior')

    description_parent_share = os.path.dirname(description_share)
    existing_gz_resource_path = os.environ.get('GZ_SIM_RESOURCE_PATH', '')
    updated_gz_resource_path = (
        f'{description_parent_share}:{existing_gz_resource_path}'
        if existing_gz_resource_path
        else description_parent_share
    )
    set_gz_resource_path = SetEnvironmentVariable(
        name='GZ_SIM_RESOURCE_PATH',
        value=updated_gz_resource_path,
    )

    world_path = os.path.join(
        gazebo_share, 'worlds', 'task1_single_lane.sdf'
    )
    bridge_config = os.path.join(
        gazebo_share, 'config', 'gz_bridge.yaml'
    )
    xacro_path = os.path.join(
        description_share, 'urdf', 'robot.urdf.xacro'
    )

    spawn_robot = LaunchConfiguration('spawn_robot')
    show_camera = LaunchConfiguration('show_camera')

    robot_description = ParameterValue(
        Command(['xacro ', xacro_path]),
        value_type=str
    )

    gazebo = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                ros_gz_sim_share,
                'launch',
                'gz_sim.launch.py'
            )
        ),
        launch_arguments={
            'gz_args': [
                '-r ', IfElseSubstitution(
                    LaunchConfiguration('headless'),
                    if_value='-s --headless-rendering ', else_value=''
                ), world_path
            ]
        }.items()
    )

    robot_state_publisher = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{
            'robot_description': robot_description,
            'use_sim_time': True
        }],
        output='screen'
    )

    spawn = Node(
        package='ros_gz_sim',
        executable='create',
        arguments=[
            '-topic', 'robot_description',
            '-name', 'robot',
            '-x', '0.0',
            '-y', LaunchConfiguration('spawn_y'),
            '-z', '0.007',
            '-Y', LaunchConfiguration('spawn_yaw')
        ],
        condition=IfCondition(spawn_robot),
        output='screen'
    )

    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        parameters=[{
            'config_file': bridge_config,
            'use_sim_time': True
        }],
        output='screen'
    )

    lidar_to_range = Node(
        package='robot_gazebo',
        executable='lidar_to_range.py',
        parameters=[{'use_sim_time': True}],
        output='screen'
    )

    lane_detector = Node(
        package='robot_perception',
        executable='lane_detector',
        parameters=[{
            'use_sim_time': True,
            'threshold': 100
        }],
        output='screen'
    )

    behavior = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(
                behavior_share,
                'launch',
                't8.launch.py'
            )
        ),
        launch_arguments={
            'task': '1',
            'odom_topic': '/odom',
            'require_lane': 'true'
        }.items()
    )

    controller = Node(
        package='robot_control',
        executable='task2_controller',
        parameters=[{
            'use_sim_time': True,
            'task': 1,
            'cruise_speed': ParameterValue(LaunchConfiguration('speed'), value_type=float),
            'odom_topic': '/odom',
        }],
        output='screen'
    )

    camera_view = Node(
        package='rqt_image_view',
        executable='rqt_image_view',
        arguments=['/lane/debug_image'],
        condition=IfCondition(show_camera),
        output='screen'
    )

    return LaunchDescription([
        DeclareLaunchArgument('headless', default_value='false'),
        DeclareLaunchArgument('spawn_y', default_value='0.20'),
        DeclareLaunchArgument('spawn_yaw', default_value='0.0'),
        DeclareLaunchArgument('speed', default_value='0.52'),
        DeclareLaunchArgument(
            'spawn_robot',
            default_value='true'
        ),
        DeclareLaunchArgument(
            'show_camera',
            default_value=IfElseSubstitution(
                LaunchConfiguration('headless'), if_value='false', else_value='true'
            )
        ),
        set_gz_resource_path,
        gazebo,
        robot_state_publisher,
        spawn,
        bridge,
        lidar_to_range,
        TimerAction(
            period=5.0,
            actions=[lane_detector]
        ),
        TimerAction(
            period=7.0,
            actions=[behavior]
        ),
        TimerAction(
            period=9.0,
            actions=[camera_view]
        ),
        TimerAction(
            period=12.0,
            actions=[controller]
        )
    ])
