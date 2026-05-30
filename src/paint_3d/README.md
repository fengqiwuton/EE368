# paint_3d

ROS package for Kinova Gen3 Lite 3D painting experiments. The package keeps the
original control, perception, calibration, and painting logic, but reorganizes it
as a standard catkin package.

## Layout

- `launch/`: user-facing launch files.
- `scripts/control/`: Kinova service and MoveIt control examples.
- `scripts/vision/`: RealSense and ArUco marker detection.
- `scripts/calibration/`: eye-hand calibration workflow.
- `scripts/painting/`: marker-guided and fixed-surface painting motions.
- `scripts/analysis/`: kinematics, Jacobian, and dynamics experiments.
- `scripts/experiments/`: path and waypoint prototypes.
- `config/`: ROS runtime config files.

## Build

```bash
cd catkin_ws
catkin_make
source devel/setup.bash
```

## Common Launches

```bash
roslaunch paint_3d arm_control.launch
roslaunch paint_3d pick_and_place.launch
roslaunch paint_3d pick_and_place_moveit.launch
roslaunch paint_3d aruco_detector.launch
roslaunch paint_3d aruco_to_base.launch
roslaunch paint_3d eye_hand_calibration.launch
roslaunch paint_3d marker_guided_paint.launch
roslaunch paint_3d fixed_surface_paint.launch
roslaunch paint_3d minimal_motion_paint.launch
```

The Kinova `kortex_driver`, MoveIt stack, and RealSense camera launch must be
available in the same ROS environment before running hardware-dependent nodes.
ArUco detection is implemented with OpenCV (`cv2.aruco`), so install an OpenCV
build that includes contrib modules, for example `pip3 install opencv-contrib-python`.
