#!/usr/bin/env python3
"""Interactive eye-in-hand calibration.

Move the arm manually or with RViz. Press Enter to record one sample after the
marker pose is stable. Type c to compute and save T_effector_camera.
"""

import argparse
import os
import sys
import time

import cv2
import moveit_commander
import numpy as np
import rospy
from geometry_msgs.msg import Pose, PoseStamped
from tf.transformations import quaternion_matrix


def pose_to_matrix(pose):
    matrix = np.eye(4)
    matrix[0, 3] = pose.position.x
    matrix[1, 3] = pose.position.y
    matrix[2, 3] = pose.position.z
    quat = [pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w]
    matrix[:3, :3] = quaternion_matrix(quat)[:3, :3]
    return matrix


def average_quaternions(quaternions):
    quaternions = np.asarray(quaternions, dtype=float)
    for i in range(len(quaternions)):
        if quaternions[i, 3] < 0.0:
            quaternions[i] *= -1.0
    accumulator = quaternions.T @ quaternions
    _, eigen_vectors = np.linalg.eigh(accumulator)
    quat = eigen_vectors[:, -1]
    if quat[3] < 0.0:
        quat *= -1.0
    return quat / np.linalg.norm(quat)


def average_poses(poses, outlier_threshold):
    if not poses:
        return None

    positions = np.array([[p.position.x, p.position.y, p.position.z] for p in poses])
    median = np.median(positions, axis=0)
    distances = np.linalg.norm(positions - median, axis=1)
    inliers = np.where(distances <= outlier_threshold)[0]
    if len(inliers) < max(3, len(poses) // 2):
        inliers = np.arange(len(poses))

    filtered = [poses[i] for i in inliers]
    avg_pos = np.mean([[p.position.x, p.position.y, p.position.z] for p in filtered], axis=0)
    avg_quat = average_quaternions(
        [[p.orientation.x, p.orientation.y, p.orientation.z, p.orientation.w] for p in filtered]
    )

    pose = Pose()
    pose.position.x = avg_pos[0]
    pose.position.y = avg_pos[1]
    pose.position.z = avg_pos[2]
    pose.orientation.x = avg_quat[0]
    pose.orientation.y = avg_quat[1]
    pose.orientation.z = avg_quat[2]
    pose.orientation.w = avg_quat[3]
    return pose, len(filtered), len(poses) - len(filtered)


class InteractiveHandEyeCalibrator:
    def __init__(self, args):
        self.args = args
        rospy.init_node("interactive_handeye_calibration")
        moveit_commander.roscpp_initialize(sys.argv)

        self.marker_buffer = []
        self.base_effector_samples = []
        self.camera_marker_samples = []

        self.robot = moveit_commander.RobotCommander(args.robot_description)
        self.group = moveit_commander.MoveGroupCommander(
            args.group,
            robot_description=args.robot_description,
            ns=args.move_group_ns,
        )
        self.subscriber = rospy.Subscriber(args.marker_topic, PoseStamped, self.marker_callback)

    def marker_callback(self, msg):
        self.marker_buffer.append(msg.pose)
        max_buffer = max(self.args.marker_samples * 3, 30)
        if len(self.marker_buffer) > max_buffer:
            self.marker_buffer = self.marker_buffer[-max_buffer:]

    def collect_marker_pose(self):
        self.marker_buffer = []
        start = time.time()
        while len(self.marker_buffer) < self.args.marker_samples and not rospy.is_shutdown():
            if time.time() - start > self.args.marker_timeout:
                rospy.logwarn(
                    "Only received %d/%d marker samples.",
                    len(self.marker_buffer),
                    self.args.marker_samples,
                )
                return None
            rospy.sleep(0.02)

        result = average_poses(self.marker_buffer, self.args.outlier_threshold)
        if result is None:
            return None
        pose, used_count, rejected_count = result
        rospy.loginfo("Marker samples averaged: used=%d rejected=%d", used_count, rejected_count)
        return pose

    def add_sample(self):
        marker_pose = self.collect_marker_pose()
        if marker_pose is None:
            rospy.logwarn("Sample skipped: marker pose unavailable.")
            return False

        effector_pose = self.group.get_current_pose().pose
        t_base_effector = pose_to_matrix(effector_pose)
        t_camera_marker = pose_to_matrix(marker_pose)

        self.base_effector_samples.append(t_base_effector)
        self.camera_marker_samples.append(t_camera_marker)

        rospy.loginfo(
            "Added sample %d: effector=(%.4f, %.4f, %.4f), marker_in_camera=(%.4f, %.4f, %.4f)",
            len(self.base_effector_samples),
            t_base_effector[0, 3],
            t_base_effector[1, 3],
            t_base_effector[2, 3],
            t_camera_marker[0, 3],
            t_camera_marker[1, 3],
            t_camera_marker[2, 3],
        )
        return True

    def compute(self):
        if len(self.base_effector_samples) < self.args.min_samples:
            rospy.logerr(
                "Need at least %d samples, currently have %d.",
                self.args.min_samples,
                len(self.base_effector_samples),
            )
            return False

        r_gripper2base = []
        t_gripper2base = []
        r_target2cam = []
        t_target2cam = []

        for t_base_effector, t_camera_marker in zip(self.base_effector_samples, self.camera_marker_samples):
            r_gripper2base.append(t_base_effector[:3, :3])
            t_gripper2base.append(t_base_effector[:3, 3])
            r_target2cam.append(t_camera_marker[:3, :3])
            t_target2cam.append(t_camera_marker[:3, 3])

        methods = [
            ("TSAI", cv2.CALIB_HAND_EYE_TSAI),
            ("PARK", cv2.CALIB_HAND_EYE_PARK),
            ("HORAUD", cv2.CALIB_HAND_EYE_HORAUD),
        ]
        method_name, method = next((item for item in methods if item[0] == self.args.method), methods[0])
        rospy.loginfo("Computing hand-eye calibration with %s using %d samples...", method_name, len(r_gripper2base))

        try:
            r_effector_camera, t_effector_camera = cv2.calibrateHandEye(
                r_gripper2base,
                t_gripper2base,
                r_target2cam,
                t_target2cam,
                method=method,
            )
        except cv2.error as exc:
            rospy.logerr("cv2.calibrateHandEye failed: %s", exc)
            return False

        t_effector_camera = np.asarray(t_effector_camera, dtype=float).reshape(3)
        matrix = np.eye(4)
        matrix[:3, :3] = r_effector_camera
        matrix[:3, 3] = t_effector_camera

        output = os.path.abspath(self.args.output)
        os.makedirs(os.path.dirname(output), exist_ok=True)
        np.save(output, matrix)

        samples_output = os.path.splitext(output)[0] + "_samples.npz"
        np.savez(
            samples_output,
            base_effector=np.array(self.base_effector_samples),
            camera_marker=np.array(self.camera_marker_samples),
        )

        rospy.loginfo("Saved T_effector_camera to %s", output)
        rospy.loginfo("Saved raw samples to %s", samples_output)
        rospy.loginfo("T_effector_camera:\n%s", matrix)
        return True

    def run(self):
        print("")
        print("Interactive hand-eye calibration")
        print("Marker board must stay fixed. Move only the robot/camera.")
        print("Commands:")
        print("  Enter : capture one sample")
        print("  c     : compute and save handeye_matrix.npy")
        print("  q     : quit")
        print("")

        while not rospy.is_shutdown():
            command = input("[sample %d] Enter/c/q > " % (len(self.base_effector_samples) + 1)).strip().lower()
            if command in ("q", "quit", "exit"):
                break
            if command in ("c", "compute"):
                self.compute()
                continue
            if command == "":
                self.add_sample()
                continue
            print("Unknown command: %s" % command)


def parse_args():
    parser = argparse.ArgumentParser(description="Interactive eye-in-hand calibration for paint_3d.")
    parser.add_argument("--marker-topic", default="/aruco_pose")
    parser.add_argument("--group", default="arm")
    parser.add_argument("--robot-description", default="robot_description")
    parser.add_argument("--move-group-ns", default="")
    parser.add_argument("--marker-samples", type=int, default=20)
    parser.add_argument("--marker-timeout", type=float, default=5.0)
    parser.add_argument("--outlier-threshold", type=float, default=0.01)
    parser.add_argument("--min-samples", type=int, default=10)
    parser.add_argument("--method", choices=("TSAI", "PARK", "HORAUD"), default="TSAI")
    parser.add_argument(
        "--output",
        default=os.path.expanduser("~/catkin_ws/src/paint_3d/config/handeye_matrix.npy"),
    )
    return parser.parse_args(rospy.myargv(argv=sys.argv)[1:])


def main():
    args = parse_args()
    calibrator = InteractiveHandEyeCalibrator(args)
    calibrator.run()


if __name__ == "__main__":
    main()
