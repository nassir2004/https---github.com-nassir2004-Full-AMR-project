# Consolidated AMR source workspace — 2026-12-23

This copy is for review. It reconstructs the latest saved workspace from the complete dashboard archive and subsequent saved patches. It is not a direct export from the Raspberry Pi; local modifications and live tuning values not saved in these archives are not included. No robot runtime code was edited during consolidation.

## Current physical launch entry points
- Task 1: `ros2 launch robot_bringup real_visual.launch.py`
- Task 2: `ros2 launch robot_bringup real_task2.launch.py`
- Dashboard is launched by default; browser URL on the prior network: http://192.168.8.172:8080
- Both launch files default to /dev/ttyACM0; verify the actual serial device on the Pi.
- Arduino source retained at firmware/new_megacode; no firmware upload.
- Historical simulation and mission launch files are preserved for reference; some reference old removed executables.
- Build/install/log artifacts are not included. This is a source archive, not a verified deployment.

## Checks during consolidation
- All 14 source archives passed ZIP integrity checks.
- All original or patched files match their selected archive bytes (SHA-256).
- 49 Python source files parsed successfully; YAML and package.xml parsed.
- Latest pure-Python Task 2 state-machine check: two opposite-direction maneuvers and duplicate pair-frame rejection passed.
- Existing test_centering and test_constant_centering: 4 individual tests passed; test_steering failed.
- Existing test_task2_logic.test_two_switches failed (it expects the old acquire transition, before the pair-return update).
- Tracker tests unavailable: OpenCV not installed in this review environment.
- ROS 2 Jazzy/colcon and physical hardware were unavailable; no ROS runtime, camera, or motor tests were performed. Do not treat this as a release certified for motion.

## Archive application order
1. AMR_Final_Dashboard.zip
2. AMR_tuning_patch.zip
3. AMR_advanced_tuning_patch(1).zip
4. AMR_Task2_live_tuning_patch.zip
5. AMR_dashboard_direction_defaults_patch.zip
6. AMR_live_telemetry_patch.zip
7. AMR_obstacle_detection_patch.zip
8. AMR_Task2_defaults_patch.zip
9. AMR_Task2_visual_alignment_patch.zip
10. AMR_reverse_visual_dashboard_patch.zip
11. AMR_Task2_camera_return_patch.zip
12. AMR_Task2_turn_fix.zip
13. AMR_Task2_no_search_timeout_patch.zip
14. AMR_Task2_pair_return_patch.zip

## File provenance

- `README_VISUAL.md` — AMR_Final_Dashboard.zip
- `firmware/new_megacode` — AMR_Final_Dashboard.zip
- `src/robot_behavior/LICENSE` — AMR_Final_Dashboard.zip
- `src/robot_behavior/config/t8_params.yaml` — AMR_Final_Dashboard.zip
- `src/robot_behavior/launch/t8.launch.py` — AMR_Final_Dashboard.zip
- `src/robot_behavior/package.xml` — AMR_Final_Dashboard.zip
- `src/robot_behavior/resource/robot_behavior` — AMR_Final_Dashboard.zip
- `src/robot_behavior/robot_behavior/__init__.py` — AMR_Final_Dashboard.zip
- `src/robot_behavior/robot_behavior/mission_manager.py` — AMR_Final_Dashboard.zip
- `src/robot_behavior/setup.cfg` — AMR_Final_Dashboard.zip
- `src/robot_behavior/setup.py` — AMR_Final_Dashboard.zip
- `src/robot_behavior/test/test_copyright.py` — AMR_Final_Dashboard.zip
- `src/robot_behavior/test/test_flake8.py` — AMR_Final_Dashboard.zip
- `src/robot_behavior/test/test_pep257.py` — AMR_Final_Dashboard.zip
- `src/robot_bringup/CMakeLists.txt` — AMR_Final_Dashboard.zip
- `src/robot_bringup/LICENSE` — AMR_Final_Dashboard.zip
- `src/robot_bringup/config/real_params.yaml` — AMR_Final_Dashboard.zip
- `src/robot_bringup/config/real_task_params.yaml` — AMR_Final_Dashboard.zip
- `src/robot_bringup/dashboard/dashboard.py` — AMR_Task2_camera_return_patch.zip
- `src/robot_bringup/dashboard/index.html` — AMR_Task2_camera_return_patch.zip
- `src/robot_bringup/launch/real_base.launch.py` — AMR_Final_Dashboard.zip
- `src/robot_bringup/launch/real_task.launch.py` — AMR_Final_Dashboard.zip
- `src/robot_bringup/launch/real_task2.launch.py` — AMR_Task2_defaults_patch.zip
- `src/robot_bringup/launch/real_visual.launch.py` — AMR_dashboard_direction_defaults_patch.zip
- `src/robot_bringup/launch/sim_task1.launch.py` — AMR_Final_Dashboard.zip
- `src/robot_bringup/launch/sim_task1.launch.py.bak` — AMR_Final_Dashboard.zip
- `src/robot_bringup/launch/sim_task2.launch.py` — AMR_Final_Dashboard.zip
- `src/robot_bringup/package.xml` — AMR_live_telemetry_patch.zip
- `src/robot_control/LICENSE` — AMR_Final_Dashboard.zip
- `src/robot_control/package.xml` — AMR_Final_Dashboard.zip
- `src/robot_control/resource/robot_control` — AMR_Final_Dashboard.zip
- `src/robot_control/robot_control/__init__.py` — AMR_Final_Dashboard.zip
- `src/robot_control/robot_control/task2_controller.py` — AMR_Final_Dashboard.zip
- `src/robot_control/setup.cfg` — AMR_Final_Dashboard.zip
- `src/robot_control/setup.py` — AMR_Final_Dashboard.zip
- `src/robot_control/test/test_copyright.py` — AMR_Final_Dashboard.zip
- `src/robot_control/test/test_flake8.py` — AMR_Final_Dashboard.zip
- `src/robot_control/test/test_lane_control.py` — AMR_Final_Dashboard.zip
- `src/robot_control/test/test_pep257.py` — AMR_Final_Dashboard.zip
- `src/robot_description/CMakeLists.txt` — AMR_Final_Dashboard.zip
- `src/robot_description/LICENSE` — AMR_Final_Dashboard.zip
- `src/robot_description/meshes/camera_Link.STL` — AMR_Final_Dashboard.zip
- `src/robot_description/meshes/caster_wheel_Link.STL` — AMR_Final_Dashboard.zip
- `src/robot_description/meshes/chassis_link.STL` — AMR_Final_Dashboard.zip
- `src/robot_description/meshes/left_wheel_Link.STL` — AMR_Final_Dashboard.zip
- `src/robot_description/meshes/right_wheel_Link.STL` — AMR_Final_Dashboard.zip
- `src/robot_description/meshes/ultrasonic_Link.STL` — AMR_Final_Dashboard.zip
- `src/robot_description/package.xml` — AMR_Final_Dashboard.zip
- `src/robot_description/urdf/robot.urdf.xacro` — AMR_Final_Dashboard.zip
- `src/robot_gazebo/CMakeLists.txt` — AMR_Final_Dashboard.zip
- `src/robot_gazebo/LICENSE` — AMR_Final_Dashboard.zip
- `src/robot_gazebo/config/gz_bridge.yaml` — AMR_Final_Dashboard.zip
- `src/robot_gazebo/package.xml` — AMR_Final_Dashboard.zip
- `src/robot_gazebo/scripts/lidar_to_range.py` — AMR_Final_Dashboard.zip
- `src/robot_gazebo/worlds/task1_single_lane.sdf` — AMR_Final_Dashboard.zip
- `src/robot_gazebo/worlds/task2_two_lane.sdf` — AMR_Final_Dashboard.zip
- `src/robot_hardware/LICENSE` — AMR_Final_Dashboard.zip
- `src/robot_hardware/package.xml` — AMR_Final_Dashboard.zip
- `src/robot_hardware/resource/robot_hardware` — AMR_Final_Dashboard.zip
- `src/robot_hardware/robot_hardware/__init__.py` — AMR_Final_Dashboard.zip
- `src/robot_hardware/robot_hardware/serial_bridge.py` — AMR_Final_Dashboard.zip
- `src/robot_hardware/setup.cfg` — AMR_Final_Dashboard.zip
- `src/robot_hardware/setup.py` — AMR_Final_Dashboard.zip
- `src/robot_hardware/test/test_copyright.py` — AMR_Final_Dashboard.zip
- `src/robot_hardware/test/test_flake8.py` — AMR_Final_Dashboard.zip
- `src/robot_hardware/test/test_pep257.py` — AMR_Final_Dashboard.zip
- `src/robot_interfaces/CMakeLists.txt` — AMR_Final_Dashboard.zip
- `src/robot_interfaces/LICENSE` — AMR_Final_Dashboard.zip
- `src/robot_interfaces/msg/LaneInfo.msg` — AMR_Final_Dashboard.zip
- `src/robot_interfaces/msg/ObstacleInfo.msg` — AMR_Final_Dashboard.zip
- `src/robot_interfaces/package.xml` — AMR_Final_Dashboard.zip
- `src/robot_perception/LICENSE` — AMR_Final_Dashboard.zip
- `src/robot_perception/package.xml` — AMR_advanced_tuning_patch(1).zip
- `src/robot_perception/resource/robot_perception` — AMR_Final_Dashboard.zip
- `src/robot_perception/robot_perception/__init__.py` — AMR_Final_Dashboard.zip
- `src/robot_perception/robot_perception/centering.py` — AMR_advanced_tuning_patch(1).zip
- `src/robot_perception/robot_perception/gstreamer_camera_node.py` — AMR_Final_Dashboard.zip
- `src/robot_perception/robot_perception/obstacle_detection_logic.py` — AMR_obstacle_detection_patch.zip
- `src/robot_perception/robot_perception/obstacle_detector.py` — AMR_obstacle_detection_patch.zip
- `src/robot_perception/robot_perception/task2.py` — AMR_Task2_pair_return_patch.zip
- `src/robot_perception/robot_perception/task2_logic.py` — AMR_Task2_pair_return_patch.zip
- `src/robot_perception/robot_perception/tracker.py` — AMR_advanced_tuning_patch(1).zip
- `src/robot_perception/robot_perception/visual_follower.py` — AMR_advanced_tuning_patch(1).zip
- `src/robot_perception/setup.cfg` — AMR_Final_Dashboard.zip
- `src/robot_perception/setup.py` — AMR_obstacle_detection_patch.zip
- `src/robot_perception/test/test_centering.py` — AMR_Final_Dashboard.zip
- `src/robot_perception/test/test_constant_centering.py` — AMR_Final_Dashboard.zip
- `src/robot_perception/test/test_task2_logic.py` — AMR_Final_Dashboard.zip
- `src/robot_perception/test/test_tracker.py` — AMR_Final_Dashboard.zip
- `src/robot_state_estimation/LICENSE` — AMR_Final_Dashboard.zip
- `src/robot_state_estimation/config/ekf.yaml` — AMR_Final_Dashboard.zip
- `src/robot_state_estimation/package.xml` — AMR_Final_Dashboard.zip
- `src/robot_state_estimation/resource/robot_state_estimation` — AMR_Final_Dashboard.zip
- `src/robot_state_estimation/robot_state_estimation/__init__.py` — AMR_Final_Dashboard.zip
- `src/robot_state_estimation/robot_state_estimation/odometry_math.py` — AMR_Final_Dashboard.zip
- `src/robot_state_estimation/robot_state_estimation/wheel_odometry.py` — AMR_Final_Dashboard.zip
- `src/robot_state_estimation/setup.cfg` — AMR_Final_Dashboard.zip
- `src/robot_state_estimation/setup.py` — AMR_Final_Dashboard.zip
- `src/robot_state_estimation/test/test_copyright.py` — AMR_Final_Dashboard.zip
- `src/robot_state_estimation/test/test_flake8.py` — AMR_Final_Dashboard.zip
- `src/robot_state_estimation/test/test_pep257.py` — AMR_Final_Dashboard.zip
