
cmake_minimum_required(VERSION 3.0.2)
project(paint_3d)

find_package(catkin REQUIRED COMPONENTS
  actionlib
  actionlib_msgs
  control_msgs
  cv_bridge
  geometry_msgs
  kortex_driver
  moveit_msgs
  nav_msgs
  roscpp
  rospy
  sensor_msgs
  std_msgs
  std_srvs
  trajectory_msgs
)

catkin_package()

catkin_install_python(PROGRAMS
  scripts/analysis/dynamics_test.py
  scripts/analysis/jacobian_test.py
  scripts/analysis/kinematics_model.py
  scripts/calibration/eye_hand_calibration.py
  scripts/calibration/interactive_handeye_calibration.py
  scripts/control/arm_moveit_control.py
  scripts/control/full_arm_workflow.py
  scripts/control/joint_nudge_test.py
  scripts/control/pick_and_place_moveit.py
  scripts/control/pick_and_place_service.py
  scripts/experiments/path_publisher.py
  scripts/experiments/waypoint_controller.py
  scripts/painting/camera_position.py
  scripts/painting/auto_contact_draw.py
  scripts/painting/fixed_surface_paint.py
  scripts/painting/marker_guided_paint.py
  scripts/painting/minimal_motion_paint.py
  scripts/painting/projected_surface_paint.py
  scripts/tools/cube_face_trajectory.py
  scripts/tools/plot_cube_trajectory.py
  scripts/vision/aruco_detector.py
  scripts/vision/aruco_to_base_detector.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY launch config
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)
