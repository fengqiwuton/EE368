#!/usr/bin/env python3
import csv
import math
import os
import sys

import moveit_commander
import numpy as np
import rospy
from geometry_msgs.msg import Pose, PoseStamped, Quaternion
from kortex_driver.msg import TwistCommand
from scipy.spatial.transform import Rotation as R
from sensor_msgs.msg import JointState
from std_msgs.msg import Float64
from tf.transformations import quaternion_matrix

current_dir = os.path.dirname(os.path.abspath(__file__))
analysis_dir = os.path.abspath(os.path.join(current_dir, "..", "analysis"))
if analysis_dir not in sys.path:
    sys.path.insert(0, analysis_dir)

from jacobian_test import NLinkArm  # noqa: E402


FREE_SPACE = 0
SOFT_CONTACT = 1
HARD_CONTACT = 2


def get_orientation_for_normal(nx, ny, nz, default_rpy_deg=(0.0, 180.0, 0.0)):
    """Return a quaternion with the tool normal aligned to the drawing surface normal."""
    r_default = R.from_euler("xyz", default_rpy_deg, degrees=True)
    v_from = np.array([0.0, 0.0, 1.0])
    v_to = np.array([nx, ny, nz])
    norm = np.linalg.norm(v_to)
    if norm < 1e-9:
        q = r_default.as_quat()
        return Quaternion(x=q[0], y=q[1], z=q[2], w=q[3])
    v_to = v_to / norm

    if np.allclose(v_from, v_to):
        q = r_default.as_quat()
        return Quaternion(x=q[0], y=q[1], z=q[2], w=q[3])

    axis = np.cross(v_from, v_to)
    axis_len = np.linalg.norm(axis)
    if axis_len < 1e-6:
        r_align = R.from_euler("x", 180, degrees=True)
    else:
        axis = axis / axis_len
        angle = np.arccos(np.clip(np.dot(v_from, v_to), -1.0, 1.0))
        r_align = R.from_rotvec(axis * angle)

    q = (r_align * r_default).as_quat()
    return Quaternion(x=q[0], y=q[1], z=q[2], w=q[3])


def rotation_from_matrix(matrix):
    if hasattr(R, "from_matrix"):
        return R.from_matrix(matrix)
    return R.from_dcm(matrix)


class AutoContactDrawer:
    def __init__(self):
        if not rospy.core.is_initialized():
            rospy.init_node("auto_contact_draw", anonymous=True)

        self.robot_name = rospy.get_param("~robot_name", "my_gen3_lite")
        self.joint_states_topic = rospy.get_param("~joint_states_topic", f"/{self.robot_name}/joint_states")
        self.velocity_topic = rospy.get_param("~velocity_topic", f"/{self.robot_name}/in/cartesian_velocity")
        self.surface_source = rospy.get_param("~surface_source", "aruco_face")
        self.draw_face = rospy.get_param("~draw_face", "top").lower()
        self.contact_calibration = rospy.get_param("~contact_calibration", True)
        self.latest_marker_pose = None
        self.marker_pose_locked = False
        self.enable_orientation_servo = rospy.get_param("~enable_orientation_servo", True)
        self.orientation_gain = rospy.get_param("~orientation_gain", 1.5)
        self.max_angular_speed = rospy.get_param("~max_angular_speed", 0.35)
        self.tool_axis_in_ee = self.normalize(rospy.get_param("~tool_axis_in_ee", [0.0, 0.0, 1.0]))
        self.pen_axis_sign = float(rospy.get_param("~pen_axis_sign", -1.0))
        self.tool_tip_length = float(rospy.get_param("~tool_tip_length", 0.0))
        self.warn_target_distance = rospy.get_param("~warn_target_distance", 0.65)
        self.orientation_mode = rospy.get_param("~orientation_mode", "normal_only")
        self.safe_approach_clearance = rospy.get_param("~safe_approach_clearance", 0.08)
        self.safe_motion_tolerance = rospy.get_param("~safe_motion_tolerance", 0.01)
        self.safe_motion_timeout = rospy.get_param("~safe_motion_timeout", 15.0)
        self.safe_motion_speed = rospy.get_param("~safe_motion_speed", 0.04)
        self.turning_forbidden_scale = rospy.get_param("~turning_forbidden_scale", 0.8)
        self.probe_u = rospy.get_param("~probe_u", 0.0)
        self.probe_v = rospy.get_param("~probe_v", 0.0)
        self.probe_start_clearance = rospy.get_param("~probe_start_clearance", 0.03)
        self.use_moveit_to_probe_start = rospy.get_param("~use_moveit_to_probe_start", False)
        self.require_contact_for_pen_down = rospy.get_param("~require_contact_for_pen_down", True)
        self.draw_contact_threshold = rospy.get_param("~draw_contact_threshold", 2.5)
        self.normal_arrival_tolerance = rospy.get_param("~normal_arrival_tolerance", 0.002)
        self.lock_contact_during_draw = rospy.get_param("~lock_contact_during_draw", True)
        self.contact_reacquire_speed = rospy.get_param("~contact_reacquire_speed", 0.003)
        self.contact_loss_threshold = rospy.get_param("~contact_loss_threshold", 1.2)
        self.free_space_leak = rospy.get_param("~free_space_leak", 0.995)
        self.soft_contact_leak = rospy.get_param("~soft_contact_leak", 0.995)
        self.max_estimated_fz = rospy.get_param("~max_estimated_fz", 12.0)
        self.fz_filter_alpha = rospy.get_param("~fz_filter_alpha", 0.15)
        self.use_moveit_gross_planning = rospy.get_param("~use_moveit_gross_planning", True)
        self.allow_velocity_fallback = rospy.get_param("~allow_velocity_fallback", False)
        self.add_object_collision = rospy.get_param("~add_object_collision", True)
        self.gross_position_only = rospy.get_param("~gross_position_only", True)
        self.align_after_gross_move = rospy.get_param("~align_after_gross_move", True)
        self.gross_keep_current_orientation = rospy.get_param("~gross_keep_current_orientation", True)

        dh_params_list = np.array(
            [
                [0, 0, 243.3 / 1000, 0],
                [math.pi / 2, 0, 10 / 1000, math.pi / 2],
                [math.pi, 280 / 1000, 0, math.pi / 2],
                [math.pi / 2, 0, 245 / 1000, math.pi / 2],
                [math.pi / 2, 0, 57 / 1000, 0],
                [-math.pi / 2, 0, 235 / 1000, -math.pi / 2],
            ]
        )
        self.arm_model = NLinkArm(dh_params_list)

        self.state = FREE_SPACE
        self.state_counter = 0

        self.base_target_force = rospy.get_param("~target_force", 6.0)
        self.target_force = self.base_target_force
        self.contact_threshold = rospy.get_param("~contact_threshold", 4.0)

        self.kp_up = rospy.get_param("~kp_up", 0.005)
        self.kd_up = rospy.get_param("~kd_up", 0.001)
        self.kp_down = rospy.get_param("~kp_down", 0.0008)
        self.kd_down = rospy.get_param("~kd_down", 0.0001)

        self.z_offset = 0.0
        self.max_z_offset = rospy.get_param("~max_z_offset", 0.015)
        self.min_z_offset = rospy.get_param("~min_z_offset", -0.03)

        self.fz_bias = 0.0
        self.calibration_samples = []
        self.calibrated = False
        self.current_fz = 0.0
        self.filtered_fz = 0.0
        self.raw_fz = 0.0
        self.is_static = True
        self.wrist_torque = 0.0
        self.prev_force_error = 0.0

        self.current_x = 0.0
        self.current_y = 0.0
        self.current_z = 0.0

        rospy.Subscriber(self.joint_states_topic, JointState, self.joint_states_callback)
        self.marker_pose_sub = rospy.Subscriber("/aruco_pose", PoseStamped, self.marker_pose_callback)
        self.vel_pub = rospy.Publisher(self.velocity_topic, TwistCommand, queue_size=1)
        self.force_fz_pub = rospy.Publisher("/force_control/auto/estimated_fz", Float64, queue_size=1)
        self.z_offset_pub = rospy.Publisher("/force_control/auto/z_offset", Float64, queue_size=1)

        self.move_group = None
        self.scene = None
        if rospy.get_param("~use_moveit_stop", True):
            try:
                moveit_commander.roscpp_initialize(sys.argv)
                robot_description = rospy.get_param("~robot_description", "robot_description")
                move_group_ns = rospy.get_param("~move_group_ns", "")
                self.robot = moveit_commander.RobotCommander(robot_description)
                self.scene = moveit_commander.PlanningSceneInterface(ns=move_group_ns)
                self.move_group = moveit_commander.MoveGroupCommander(
                    "arm", robot_description=robot_description, ns=move_group_ns
                )
                self.move_group.set_max_velocity_scaling_factor(0.1)
                self.move_group.set_max_acceleration_scaling_factor(0.1)
            except Exception as exc:
                rospy.logwarn("MoveIt helper initialization failed; continuing with velocity control only: %s", exc)

    def marker_pose_callback(self, msg):
        if self.marker_pose_locked:
            return
        self.latest_marker_pose = msg.pose
        self.marker_pose_locked = True
        if hasattr(self, "marker_pose_sub") and self.marker_pose_sub is not None:
            self.marker_pose_sub.unregister()
            self.marker_pose_sub = None
        rospy.loginfo("Locked one ArUco pose and unsubscribed from /aruco_pose.")

    @staticmethod
    def pose_to_matrix(pose):
        matrix = np.eye(4)
        matrix[0, 3] = pose.position.x
        matrix[1, 3] = pose.position.y
        matrix[2, 3] = pose.position.z
        q = [pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w]
        matrix[:3, :3] = quaternion_matrix(q)[:3, :3]
        return matrix

    def load_handeye_matrix(self):
        matrix_file = rospy.get_param("~handeye_matrix_file", "handeye_matrix.npy")
        if os.path.exists(matrix_file):
            rospy.loginfo("Loaded hand-eye matrix from %s", matrix_file)
            return np.load(matrix_file)

        values = rospy.get_param("~handeye_matrix", None)
        if values is not None:
            rospy.loginfo("Loaded hand-eye matrix from ROS parameter")
            return np.array(values, dtype=float).reshape(4, 4)

        rospy.logwarn("No hand-eye matrix found. Using identity for test only.")
        return np.eye(4)

    @staticmethod
    def normalize(vector):
        vector = np.array(vector, dtype=float)
        norm = np.linalg.norm(vector)
        if norm < 1e-9:
            raise RuntimeError("zero-length vector")
        return vector / norm

    def wait_for_marker_transform(self):
        timeout = rospy.get_param("~marker_timeout", 5.0)
        start_time = rospy.get_time()
        rospy.loginfo("Waiting for one /aruco_pose sample; marker is treated as cuboid top-face frame...")
        while self.latest_marker_pose is None and not rospy.is_shutdown():
            if rospy.get_time() - start_time > timeout:
                raise RuntimeError("Timed out waiting for /aruco_pose")
            rospy.sleep(0.05)

        current_effector_pose = self.move_group.get_current_pose().pose if self.move_group is not None else None
        if current_effector_pose is None:
            raise RuntimeError("MoveIt helper is required for ArUco hand-eye transform")

        t_base_effector = self.pose_to_matrix(current_effector_pose)
        t_camera_marker = self.pose_to_matrix(self.latest_marker_pose)
        t_effector_camera = self.load_handeye_matrix()
        t_base_marker = t_base_effector @ t_effector_camera @ t_camera_marker

        object_offset = np.eye(4)
        object_offset[:3, 3] = np.array(rospy.get_param("~object_offset_xyz", [0.0, 0.0, 0.0]), dtype=float)
        return t_base_marker @ object_offset

    def get_surface_frame_from_aruco(self):
        dims = np.array(rospy.get_param("~object_dimensions", [0.10, 0.08, 0.06]), dtype=float)
        t_base_object = self.wait_for_marker_transform()
        origin = t_base_object[:3, 3]
        rot = t_base_object[:3, :3]

        x_axis = rot[:, 0]
        y_axis = rot[:, 1]
        z_axis = rot[:, 2]
        x_half, y_half, z_size = dims[0] / 2.0, dims[1] / 2.0, dims[2]

        if self.draw_face == "top":
            local_origin = np.array([0.0, 0.0, 0.0])
            u_axis, v_axis, normal = x_axis, y_axis, z_axis
        elif self.draw_face == "front":
            local_origin = np.array([0.0, -y_half, -z_size / 2.0])
            u_axis, v_axis, normal = x_axis, -z_axis, -y_axis
        elif self.draw_face == "back":
            local_origin = np.array([0.0, y_half, -z_size / 2.0])
            u_axis, v_axis, normal = x_axis, -z_axis, y_axis
        elif self.draw_face == "left":
            local_origin = np.array([-x_half, 0.0, -z_size / 2.0])
            u_axis, v_axis, normal = y_axis, -z_axis, -x_axis
        elif self.draw_face == "right":
            local_origin = np.array([x_half, 0.0, -z_size / 2.0])
            u_axis, v_axis, normal = y_axis, -z_axis, x_axis
        elif self.draw_face == "bottom":
            local_origin = np.array([0.0, 0.0, -z_size])
            u_axis, v_axis, normal = x_axis, y_axis, -z_axis
        else:
            raise RuntimeError("Unsupported draw_face: %s" % self.draw_face)

        surface_origin = origin + rot @ local_origin
        rospy.loginfo(
            "Surface frame from ArUco: face=%s origin=(%.4f, %.4f, %.4f), normal=(%.4f, %.4f, %.4f)",
            self.draw_face,
            surface_origin[0],
            surface_origin[1],
            surface_origin[2],
            normal[0],
            normal[1],
            normal[2],
        )
        return {
            "origin": surface_origin,
            "u": self.normalize(u_axis),
            "v": self.normalize(v_axis),
            "normal": self.normalize(normal),
            "object_dimensions": dims,
            "object_top_center": origin,
            "object_axes": rot,
        }

    def add_object_collision_box(self, surface_frame):
        if not self.add_object_collision or self.scene is None:
            return

        dims = np.array(surface_frame.get("object_dimensions", [0.10, 0.08, 0.06]), dtype=float)
        top_center = np.array(surface_frame.get("object_top_center", np.zeros(3)), dtype=float)
        axes = np.array(surface_frame.get("object_axes", np.eye(3)), dtype=float)
        center = top_center + axes @ np.array([0.0, 0.0, -dims[2] / 2.0])
        quat = rotation_from_matrix(axes).as_quat()

        pose = PoseStamped()
        pose.header.frame_id = self.robot.get_planning_frame() if hasattr(self, "robot") else "base_link"
        pose.pose.position.x = center[0]
        pose.pose.position.y = center[1]
        pose.pose.position.z = center[2]
        pose.pose.orientation.x = quat[0]
        pose.pose.orientation.y = quat[1]
        pose.pose.orientation.z = quat[2]
        pose.pose.orientation.w = quat[3]

        self.scene.remove_world_object("paint_3d_object")
        rospy.sleep(0.2)
        self.scene.add_box("paint_3d_object", pose, size=(float(dims[0]), float(dims[1]), float(dims[2])))
        rospy.loginfo(
            "Added object collision box: center=(%.4f, %.4f, %.4f), size=(%.3f, %.3f, %.3f)",
            center[0],
            center[1],
            center[2],
            dims[0],
            dims[1],
            dims[2],
        )

    def turning_clearance(self, surface_frame):
        dims = np.array(surface_frame.get("object_dimensions", [0.10, 0.08, 0.06]), dtype=float)
        forbidden_extra = self.turning_forbidden_scale * float(np.max(dims))
        clearance = self.safe_approach_clearance + forbidden_extra
        rospy.loginfo(
            "Turning forbidden zone enabled: object max size=%.3fm, scale=%.2f, safe normal clearance=%.3fm",
            np.max(dims),
            self.turning_forbidden_scale,
            clearance,
        )
        return clearance

    def point_in_expanded_object_zone(self, point, surface_frame):
        dims = np.array(surface_frame.get("object_dimensions", [0.10, 0.08, 0.06]), dtype=float)
        top_center = np.array(surface_frame.get("object_top_center", np.zeros(3)), dtype=float)
        axes = np.array(surface_frame.get("object_axes", np.eye(3)), dtype=float)
        local = axes.T @ (np.array(point, dtype=float) - top_center)

        half_x = dims[0] * (0.5 + self.turning_forbidden_scale)
        half_y = dims[1] * (0.5 + self.turning_forbidden_scale)
        z_min = -dims[2] - self.safe_approach_clearance
        z_max = self.safe_approach_clearance
        return (
            abs(local[0]) <= half_x
            and abs(local[1]) <= half_y
            and z_min <= local[2] <= z_max
        )

    def assert_safe_motion_segment(self, start, target, surface_frame, label):
        samples = rospy.get_param("~forbidden_segment_samples", 30)
        start = np.array(start, dtype=float)
        target = np.array(target, dtype=float)
        for i in range(samples + 1):
            ratio = i / float(samples)
            point = start + ratio * (target - start)
            if self.point_in_expanded_object_zone(point, surface_frame):
                rospy.logerr(
                    "Safe motion to %s would enter expanded object zone at sample %d/%d: (%.4f, %.4f, %.4f). Aborting before moving.",
                    label,
                    i,
                    samples,
                    point[0],
                    point[1],
                    point[2],
                )
                return False
        return True

    def joint_states_callback(self, msg):
        thetas = msg.position[0:6]
        torques = msg.effort[0:6]
        velocities = msg.velocity[0:6] if msg.velocity else []

        if len(thetas) < 6 or len(torques) < 6 or len(velocities) < 6:
            return

        tool_pose = self.arm_model.forward_kinematics(thetas)
        self.current_x = tool_pose[0]
        self.current_y = tool_pose[1]
        self.current_z = tool_pose[2]

        jacobian = self.arm_model.basic_jacobian(thetas)
        try:
            tool_force = np.linalg.pinv(jacobian.T).dot(torques)
        except Exception:
            return

        raw_fz = tool_force[2]
        self.wrist_torque = abs(torques[5])
        self.is_static = all(abs(v) < 0.005 for v in velocities)

        if not self.calibrated:
            self.calibration_samples.append(raw_fz)
            if len(self.calibration_samples) >= 40:
                self.fz_bias = np.mean(self.calibration_samples)
                self.calibrated = True
                self.filtered_fz = 0.0
                rospy.loginfo("Force bias calibration finished. Z bias: %.2f N", self.fz_bias)
            return

        estimated_fz = abs(raw_fz - self.fz_bias)
        self.current_fz = min(estimated_fz, self.max_estimated_fz)
        self.filtered_fz = (1.0 - self.fz_filter_alpha) * self.filtered_fz + self.fz_filter_alpha * self.current_fz
        if self.state == FREE_SPACE and self.is_static and self.current_fz < 2.0:
            self.fz_bias = 0.9995 * self.fz_bias + 0.0005 * raw_fz
            estimated_fz = abs(raw_fz - self.fz_bias)
            self.current_fz = min(estimated_fz, self.max_estimated_fz)
            self.filtered_fz = (1.0 - self.fz_filter_alpha) * self.filtered_fz + self.fz_filter_alpha * self.current_fz

        self.force_fz_pub.publish(Float64(self.filtered_fz))

    def publish_stop(self, count=10, sleep_s=0.005):
        stop_cmd = TwistCommand()
        stop_cmd.reference_frame = 3
        for _ in range(count):
            self.vel_pub.publish(stop_cmd)
            rospy.sleep(sleep_s)

    def current_effector_matrix(self):
        if self.move_group is None:
            return None
        try:
            return self.pose_to_matrix(self.move_group.get_current_pose().pose)
        except Exception as exc:
            rospy.logwarn_throttle(2.0, "Could not read current end-effector pose: %s", exc)
            return None

    def current_control_position(self):
        t_base_ee = self.current_effector_matrix()
        if t_base_ee is not None:
            return t_base_ee[:3, 3]
        return np.array([self.current_x, self.current_y, self.current_z], dtype=float)

    def desired_pen_axis(self, surface_normal):
        return self.normalize(self.pen_axis_sign * self.normalize(surface_normal))

    def flange_target_from_tip_target(self, tip_target, desired_axis):
        return np.array(tip_target, dtype=float) - desired_axis * self.tool_tip_length

    def pose_for_flange_target(self, flange_target, surface_normal):
        desired_z = self.desired_pen_axis(surface_normal)
        if self.orientation_mode == "normal_only":
            current_matrix = self.current_effector_matrix()
            current_rot = current_matrix[:3, :3] if current_matrix is not None else np.eye(3)
            current_axis = self.normalize(current_rot @ self.tool_axis_in_ee)
            axis = np.cross(current_axis, desired_z)
            axis_norm = np.linalg.norm(axis)
            if axis_norm < 1e-8:
                if np.dot(current_axis, desired_z) > 0.0:
                    rot_align = np.eye(3)
                else:
                    reference = np.array([1.0, 0.0, 0.0])
                    if abs(float(np.dot(reference, current_axis))) > 0.95:
                        reference = np.array([0.0, 1.0, 0.0])
                    axis = self.normalize(np.cross(current_axis, reference))
                    rot_align = R.from_rotvec(axis * math.pi).as_matrix()
            else:
                axis = axis / axis_norm
                angle = math.acos(float(np.clip(np.dot(current_axis, desired_z), -1.0, 1.0)))
                rot_align = R.from_rotvec(axis * angle).as_matrix()
            rot = rot_align @ current_rot
        else:
            reference = np.array([0.0, 0.0, 1.0])
            if abs(float(np.dot(reference, desired_z))) > 0.95:
                reference = np.array([1.0, 0.0, 0.0])

            target_x = self.normalize(np.cross(reference, desired_z))
            target_y = self.normalize(np.cross(desired_z, target_x))
            target_basis = np.column_stack((target_x, target_y, desired_z))

            source_z = self.tool_axis_in_ee
            source_reference = np.array([0.0, 0.0, 1.0])
            if abs(float(np.dot(source_reference, source_z))) > 0.95:
                source_reference = np.array([1.0, 0.0, 0.0])
            source_x = self.normalize(np.cross(source_reference, source_z))
            source_y = self.normalize(np.cross(source_z, source_x))
            source_basis = np.column_stack((source_x, source_y, source_z))

            rot = target_basis @ source_basis.T
        quat = rotation_from_matrix(rot).as_quat()

        pose = Pose()
        pose.position.x = flange_target[0]
        pose.position.y = flange_target[1]
        pose.position.z = flange_target[2]
        pose.orientation.x = quat[0]
        pose.orientation.y = quat[1]
        pose.orientation.z = quat[2]
        pose.orientation.w = quat[3]
        return pose

    def moveit_plan_to_flange_target(self, flange_target, surface_normal, label):
        if not self.use_moveit_gross_planning or self.move_group is None:
            return None

        self.move_group.set_start_state_to_current_state()
        self.move_group.set_planning_time(rospy.get_param("~gross_planning_time", 20.0))
        self.move_group.set_num_planning_attempts(rospy.get_param("~gross_planning_attempts", 20))
        self.move_group.set_max_velocity_scaling_factor(rospy.get_param("~gross_velocity_scale", 0.08))
        self.move_group.set_max_acceleration_scaling_factor(rospy.get_param("~gross_acceleration_scale", 0.08))
        self.move_group.set_goal_position_tolerance(rospy.get_param("~gross_position_tolerance", 0.02))
        self.move_group.set_goal_orientation_tolerance(rospy.get_param("~gross_orientation_tolerance", 0.35))

        if self.gross_position_only:
            if self.gross_keep_current_orientation:
                current_pose = self.move_group.get_current_pose().pose
                current_pose.position.x = flange_target[0]
                current_pose.position.y = flange_target[1]
                current_pose.position.z = flange_target[2]
                self.move_group.set_pose_target(current_pose)
                rospy.loginfo("Planning gross MoveIt path to %s with current orientation kept...", label)
            else:
                self.move_group.set_position_target(np.array(flange_target, dtype=float).tolist())
                rospy.loginfo("Planning gross MoveIt position-only path to %s with free orientation...", label)
        else:
            pose = self.pose_for_flange_target(flange_target, surface_normal)
            self.move_group.set_pose_target(pose)
            rospy.loginfo("Planning gross MoveIt 6D pose path to %s...", label)

        plan_result = self.move_group.plan()
        if isinstance(plan_result, tuple):
            success = bool(plan_result[0])
            plan = plan_result[1]
        else:
            plan = plan_result
            success = bool(getattr(plan, "joint_trajectory", None) and plan.joint_trajectory.points)

        self.move_group.clear_pose_targets()
        if not success:
            rospy.logwarn("MoveIt failed to plan gross path to %s", label)
            return False

        if rospy.get_param("~gross_plan_only", False):
            rospy.loginfo("Gross plan to %s succeeded; gross_plan_only=true, not executing.", label)
            return True

        rospy.loginfo("Executing gross MoveIt path to %s...", label)
        ok = self.move_group.execute(plan, wait=True)
        self.move_group.stop()
        self.move_group.clear_pose_targets()
        if not ok:
            rospy.logwarn("MoveIt execution failed for gross path to %s", label)
            return False
        if self.gross_position_only:
            return self.align_orientation_in_place(surface_normal, label)
        return True

    def orientation_velocity(self, surface_normal):
        if not self.enable_orientation_servo:
            return np.zeros(3)

        t_base_ee = self.current_effector_matrix()
        if t_base_ee is None:
            return np.zeros(3)

        current_axis = self.normalize(t_base_ee[:3, :3] @ self.tool_axis_in_ee)
        desired_axis = self.desired_pen_axis(surface_normal)
        axis_error = np.cross(current_axis, desired_axis)
        angular_velocity = self.orientation_gain * axis_error
        speed = np.linalg.norm(angular_velocity)
        if speed > self.max_angular_speed:
            angular_velocity = angular_velocity / speed * self.max_angular_speed
        return angular_velocity

    def orientation_error_angle(self, surface_normal):
        t_base_ee = self.current_effector_matrix()
        if t_base_ee is None:
            return None
        current_axis = self.normalize(t_base_ee[:3, :3] @ self.tool_axis_in_ee)
        desired_axis = self.desired_pen_axis(surface_normal)
        return math.acos(float(np.clip(np.dot(current_axis, desired_axis), -1.0, 1.0)))

    def align_orientation_in_place(self, surface_normal, label):
        if not self.enable_orientation_servo or not self.align_after_gross_move:
            return True

        timeout = rospy.get_param("~orientation_align_timeout", 8.0)
        tolerance = rospy.get_param("~orientation_align_tolerance", 0.08)
        rate_hz = rospy.get_param("~servo_rate", 40)
        rate = rospy.Rate(rate_hz)
        start_time = rospy.get_time()

        rospy.loginfo("Aligning tool orientation at %s...", label)
        while not rospy.is_shutdown():
            angle = self.orientation_error_angle(surface_normal)
            if angle is not None and angle <= tolerance:
                self.publish_stop(count=8, sleep_s=0.01)
                rospy.loginfo("Tool orientation aligned at %s, angle error=%.3frad", label, angle)
                return True

            if rospy.get_time() - start_time > timeout:
                self.publish_stop(count=8, sleep_s=0.01)
                if angle is None:
                    rospy.logwarn("Timed out aligning orientation at %s, angle error unknown", label)
                else:
                    rospy.logwarn("Timed out aligning orientation at %s, angle error=%.3frad", label, angle)
                return False

            angular_velocity = self.orientation_velocity(surface_normal)
            cmd = TwistCommand()
            cmd.reference_frame = 3
            cmd.duration = 0
            cmd.twist.angular_x = angular_velocity[0]
            cmd.twist.angular_y = angular_velocity[1]
            cmd.twist.angular_z = angular_velocity[2]
            self.vel_pub.publish(cmd)
            rate.sleep()

    def servo_to_flange_target(
        self,
        flange_target,
        surface_normal,
        label="safe target",
        surface_frame=None,
        enforce_forbidden_zone=True,
    ):
        rate_hz = rospy.get_param("~servo_rate", 40)
        rate = rospy.Rate(rate_hz)
        start_time = rospy.get_time()
        target = np.array(flange_target, dtype=float)
        normal = self.normalize(surface_normal)
        gain = rospy.get_param("~safe_motion_gain", 0.8)

        rospy.loginfo(
            "Moving to %s: flange target=(%.4f, %.4f, %.4f)",
            label,
            target[0],
            target[1],
            target[2],
        )

        moveit_result = self.moveit_plan_to_flange_target(target, normal, label)
        if moveit_result is True:
            return True
        if moveit_result is False and not self.allow_velocity_fallback:
            return False

        current_at_start = self.current_control_position()
        if surface_frame is not None and enforce_forbidden_zone:
            if not self.assert_safe_motion_segment(current_at_start, target, surface_frame, label):
                return False

        while not rospy.is_shutdown():
            current = self.current_control_position()
            if (
                surface_frame is not None
                and enforce_forbidden_zone
                and self.point_in_expanded_object_zone(current, surface_frame)
            ):
                self.publish_stop(count=8, sleep_s=0.01)
                rospy.logerr("Safe motion entered expanded object zone during %s. Stopping.", label)
                return False
            error = target - current
            distance = float(np.linalg.norm(error))
            if distance <= self.safe_motion_tolerance:
                self.publish_stop(count=8, sleep_s=0.01)
                rospy.loginfo("Reached %s, distance=%.4fm", label, distance)
                return True

            if rospy.get_time() - start_time > self.safe_motion_timeout:
                self.publish_stop(count=8, sleep_s=0.01)
                rospy.logwarn("Timed out moving to %s, remaining distance=%.4fm", label, distance)
                return False

            velocity = gain * error
            speed = np.linalg.norm(velocity)
            if speed > self.safe_motion_speed:
                velocity = velocity / speed * self.safe_motion_speed

            angular_velocity = self.orientation_velocity(normal)
            cmd = TwistCommand()
            cmd.reference_frame = 3
            cmd.duration = 0
            cmd.twist.linear_x = velocity[0]
            cmd.twist.linear_y = velocity[1]
            cmd.twist.linear_z = velocity[2]
            cmd.twist.angular_x = angular_velocity[0]
            cmd.twist.angular_y = angular_velocity[1]
            cmd.twist.angular_z = angular_velocity[2]
            self.vel_pub.publish(cmd)
            rate.sleep()

    def run_contact_calibration(self, surface_frame, start_local):
        rospy.loginfo("Starting contact calibration along selected surface normal...")
        self.state = FREE_SPACE
        self.calibrated = False
        self.calibration_samples = []
        rospy.loginfo("Holding still for bias calibration...")
        rospy.sleep(rospy.get_param("~pre_touchdown_settle_time", 1.5))

        while not self.calibrated and not rospy.is_shutdown():
            rospy.sleep(0.1)

        rate_hz = rospy.get_param("~servo_rate", 40)
        rate = rospy.Rate(rate_hz)

        nominal_start = self.surface_point(surface_frame, start_local["x"], start_local["y"], start_local["z_nominal"])
        normal = surface_frame["normal"]
        desired_axis = self.desired_pen_axis(normal)
        nominal_start = self.flange_target_from_tip_target(nominal_start, desired_axis)

        down_cmd = TwistCommand()
        down_cmd.reference_frame = 3
        touchdown_speed = abs(rospy.get_param("~touchdown_speed", 0.005))
        approach = -normal * touchdown_speed
        down_cmd.twist.linear_x = approach[0]
        down_cmd.twist.linear_y = approach[1]
        down_cmd.twist.linear_z = approach[2]

        recent_forces = []
        verify_size = rospy.get_param("~touchdown_verify_size", 7)
        force_threshold = rospy.get_param("~touchdown_force_threshold", 12.0)
        ignore_cycles = rospy.get_param("~touchdown_ignore_cycles", 60)
        loop_count = 0

        while not rospy.is_shutdown():
            loop_count += 1
            recent_forces.append(self.filtered_fz)
            if len(recent_forces) > verify_size:
                recent_forces.pop(0)

            if loop_count % 15 == 0:
                rospy.loginfo(
                    "Touchdown searching along normal=(%.3f, %.3f, %.3f). Fz=%.2f N window=%s",
                    normal[0],
                    normal[1],
                    normal[2],
                    self.filtered_fz,
                    [round(f, 2) for f in recent_forces],
                )

            if loop_count > ignore_cycles:
                if len(recent_forces) >= verify_size and all(f >= force_threshold for f in recent_forces):
                    rospy.loginfo("Surface contact detected. filtered Fz window=%s", [round(f, 2) for f in recent_forces])
                    self.publish_stop(count=10, sleep_s=0.005)
                    rospy.sleep(0.5)

                    contact_point = np.array([self.current_x, self.current_y, self.current_z], dtype=float)
                    normal_offset = float(np.dot(contact_point - nominal_start, normal))
                    rospy.loginfo(
                        "Contact calibration locked: point=(%.4f, %.4f, %.4f), normal_offset=%.4f m",
                        contact_point[0],
                        contact_point[1],
                        contact_point[2],
                        normal_offset,
                    )
                    return normal_offset

            angular_velocity = self.orientation_velocity(normal)
            down_cmd.twist.angular_x = angular_velocity[0]
            down_cmd.twist.angular_y = angular_velocity[1]
            down_cmd.twist.angular_z = angular_velocity[2]
            self.vel_pub.publish(down_cmd)
            rate.sleep()

        raise RuntimeError("Touchdown aborted")

    def move_from_safe_to_probe_start_with_guard(self, surface_frame):
        normal = surface_frame["normal"]
        probe_tip = self.surface_point(
            surface_frame,
            self.probe_u,
            self.probe_v,
            self.probe_start_clearance,
        )
        desired_axis = self.desired_pen_axis(normal)
        probe_flange = self.flange_target_from_tip_target(probe_tip, desired_axis)

        if self.use_moveit_to_probe_start:
            rospy.logwarn(
                "use_moveit_to_probe_start=true: MoveIt has no contact force stop. Use only after tool axis is verified."
            )
            return self.servo_to_flange_target(
                probe_flange,
                normal,
                label="probe start before touchdown",
                surface_frame=surface_frame,
                enforce_forbidden_zone=False,
            )

        rospy.loginfo(
            "Moving to probe start with guarded velocity control: u=%.3f v=%.3f clearance=%.3fm",
            self.probe_u,
            self.probe_v,
            self.probe_start_clearance,
        )
        rate_hz = rospy.get_param("~servo_rate", 40)
        rate = rospy.Rate(rate_hz)
        timeout = rospy.get_param("~probe_start_timeout", 12.0)
        speed_limit = rospy.get_param("~probe_start_speed", 0.015)
        contact_stop_force = rospy.get_param("~probe_start_contact_stop_force", 2.0)
        tolerance = rospy.get_param("~probe_start_tolerance", 0.012)
        start_time = rospy.get_time()

        while not rospy.is_shutdown():
            current = self.current_control_position()
            error = probe_flange - current
            distance = float(np.linalg.norm(error))
            if distance <= tolerance:
                self.publish_stop(count=8, sleep_s=0.01)
                rospy.loginfo("Reached guarded probe start, distance=%.4fm", distance)
                return True

            if self.filtered_fz >= contact_stop_force:
                self.publish_stop(count=12, sleep_s=0.01)
                rospy.logwarn(
                    "Stopped before probe start because contact force %.2fN exceeded %.2fN.",
                    self.filtered_fz,
                    contact_stop_force,
                )
                return True

            if rospy.get_time() - start_time > timeout:
                self.publish_stop(count=8, sleep_s=0.01)
                rospy.logwarn("Timed out moving to guarded probe start, remaining distance=%.4fm", distance)
                return False

            velocity = error
            norm = np.linalg.norm(velocity)
            if norm > speed_limit:
                velocity = velocity / norm * speed_limit

            angular_velocity = self.orientation_velocity(normal)
            cmd = TwistCommand()
            cmd.reference_frame = 3
            cmd.duration = 0
            cmd.twist.linear_x = velocity[0]
            cmd.twist.linear_y = velocity[1]
            cmd.twist.linear_z = velocity[2]
            cmd.twist.angular_x = angular_velocity[0]
            cmd.twist.angular_y = angular_velocity[1]
            cmd.twist.angular_z = angular_velocity[2]
            self.vel_pub.publish(cmd)
            rate.sleep()

        return False

    @staticmethod
    def surface_point(surface_frame, u_value, v_value, normal_value):
        return (
            surface_frame["origin"]
            + u_value * surface_frame["u"]
            + v_value * surface_frame["v"]
            + normal_value * surface_frame["normal"]
        )

    def update_force_control(self, fz_val, state, dt=0.025):
        if not self.calibrated:
            self.z_offset = 0.0
            self.prev_force_error = 0.0
            return 0.0, 0.0

        v_z_comp = 0.0
        if state == FREE_SPACE:
            self.z_offset = self.free_space_leak * self.z_offset
            self.prev_force_error = 0.0
        elif state == SOFT_CONTACT:
            v_z_comp = -0.002
            self.z_offset = self.soft_contact_leak * self.z_offset + v_z_comp * dt
            self.prev_force_error = 0.0
        elif state == HARD_CONTACT:
            force_error = self.target_force - fz_val
            d_error = (force_error - self.prev_force_error) / dt if dt > 0 else 0.0
            self.prev_force_error = force_error

            if force_error < -1.5:
                v_z_comp = -(self.kp_up * (force_error + 1.5) + self.kd_up * d_error)
            elif force_error < 0:
                v_z_comp = 0.0
            else:
                v_z_comp = -(self.kp_down * force_error + self.kd_down * d_error)
            v_z_comp = np.clip(v_z_comp, -0.008, 0.008)
            self.z_offset = 0.995 * self.z_offset + v_z_comp * dt

        self.z_offset = np.clip(self.z_offset, self.min_z_offset, self.max_z_offset)
        self.z_offset_pub.publish(Float64(self.z_offset))
        return self.z_offset, v_z_comp

    def load_waypoints(self, csv_file):
        waypoints = []
        with open(csv_file, "r") as file_obj:
            reader = csv.DictReader(file_obj)
            for row in reader:
                waypoints.append(
                    {
                        "x": float(row["x_m"]),
                        "y": float(row["y_m"]),
                        "z_nominal": float(row["z_m"]),
                        "u": float(row["u_m"]) if row.get("u_m") not in [None, ""] else None,
                        "v": float(row["v_m"]) if row.get("v_m") not in [None, ""] else None,
                        "n_local": float(row["normal_offset_m"]) if row.get("normal_offset_m") not in [None, ""] else None,
                        "nx": float(row["nx"]),
                        "ny": float(row["ny"]),
                        "nz": float(row["nz"]),
                        "stroke_id": int(row["stroke_id"]),
                        "phase": row["phase"],
                        "face": row.get("face", ""),
                        "pen_down": int(row.get("pen_down", "1")) if row.get("pen_down", "") != "" else 1,
                    }
                )
        return waypoints

    @staticmethod
    def source_local_delta(waypoint, reference):
        if waypoint.get("u") is not None and waypoint.get("v") is not None and waypoint.get("n_local") is not None:
            return waypoint["u"], waypoint["v"], waypoint["n_local"]

        dx = waypoint["x"] - reference["x"]
        dy = waypoint["y"] - reference["y"]
        dz = waypoint["z_nominal"] - reference["z_nominal"]
        face = (waypoint.get("face") or reference.get("face") or "top").lower()
        if face == "top":
            return dx, dy, dz
        if face == "front":
            return dx, dz, -dy
        if face == "right":
            return dy, dz, dx
        if face == "back":
            return -dx, dz, dy
        if face == "left":
            return -dy, dz, -dx
        if face == "bottom":
            return dx, -dy, -dz
        return dx, dy, dz

    def align_waypoints_to_surface(self, raw_waypoints, surface_frame, normal_offset):
        first_draw_idx = 0
        for idx, waypoint in enumerate(raw_waypoints):
            if waypoint["phase"] in ["draw", "touch_down"]:
                first_draw_idx = idx
                break

        ref = raw_waypoints[first_draw_idx]
        aligned = []
        for waypoint in raw_waypoints:
            local_u, local_v, local_n = self.source_local_delta(waypoint, ref)
            local_n += normal_offset
            point = self.surface_point(surface_frame, local_u, local_v, local_n)
            normal = surface_frame["normal"]
            aligned.append(
                {
                    "x": point[0],
                    "y": point[1],
                    "z_nominal": point[2],
                    "nx": normal[0],
                    "ny": normal[1],
                    "nz": normal[2],
                    "phase": waypoint["phase"],
                    "stroke_id": waypoint["stroke_id"],
                    "pen_down": waypoint.get("pen_down", 1),
                }
            )
        return aligned

    def execute_and_draw(self, csv_file):
        rospy.loginfo("Loading drawing trajectory CSV: %s", csv_file)
        raw_waypoints = self.load_waypoints(csv_file)
        if not raw_waypoints:
            raise RuntimeError("CSV contains no waypoints")

        if self.surface_source == "aruco_face":
            surface_frame = self.get_surface_frame_from_aruco()
            self.add_object_collision_box(surface_frame)
            first_draw = next((wp for wp in raw_waypoints if wp["phase"] in ["draw", "touch_down"]), raw_waypoints[0])
            start_u, start_v, start_n = self.source_local_delta(first_draw, first_draw)
            start_local = {"x": start_u, "y": start_v, "z_nominal": start_n}
            expected_start = self.surface_point(surface_frame, start_u, start_v, start_n)
            turn_clearance = self.turning_clearance(surface_frame)
            safe_start_tip = self.surface_point(
                surface_frame,
                start_u,
                start_v,
                start_n + turn_clearance,
            )
            safe_start_flange = self.flange_target_from_tip_target(
                safe_start_tip,
                self.desired_pen_axis(surface_frame["normal"]),
            )
            current = np.array([self.current_x, self.current_y, self.current_z], dtype=float)
            rospy.loginfo(
                "Expected first tip target from ArUco: (%.4f, %.4f, %.4f), current FK: (%.4f, %.4f, %.4f), distance=%.3fm",
                expected_start[0],
                expected_start[1],
                expected_start[2],
                current[0],
                current[1],
                current[2],
                np.linalg.norm(expected_start - current),
            )
            if np.linalg.norm(expected_start - current) > self.warn_target_distance:
                rospy.logwarn(
                    "First target is far from the current arm pose. Check marker pose, hand-eye matrix, object dimensions, and object placement."
                )
            if not self.servo_to_flange_target(
                safe_start_flange,
                surface_frame["normal"],
                label="safe turn point outside expanded object zone",
                surface_frame=surface_frame,
            ):
                raise RuntimeError("Failed to reach safe turn point without entering expanded object zone")

            if not self.move_from_safe_to_probe_start_with_guard(surface_frame):
                raise RuntimeError("Failed to reach probe start before touchdown")
            if self.contact_calibration:
                rospy.loginfo("Orientation is aligned outside the object zone. Probing selected face to lock real contact offset.")
                probe_local = {"x": self.probe_u, "y": self.probe_v, "z_nominal": 0.0}
                normal_offset = self.run_contact_calibration(surface_frame, probe_local)
            else:
                normal_offset = rospy.get_param("~normal_offset", 0.0)
            waypoints = self.align_waypoints_to_surface(raw_waypoints, surface_frame, normal_offset)
            rospy.loginfo("Trajectory aligned to ArUco-defined %s face. Starting velocity servo drawing...", self.draw_face)
        else:
            # Legacy fallback: use base-frame touchdown as drawing origin.
            contact_offset_frame = {
                "origin": np.zeros(3),
                "u": np.array([1.0, 0.0, 0.0]),
                "v": np.array([0.0, 1.0, 0.0]),
                "normal": np.array([0.0, 0.0, 1.0]),
            }
            normal_offset = self.run_contact_calibration(
                contact_offset_frame,
                {"x": self.current_x, "y": self.current_y, "z_nominal": self.current_z},
            )
            waypoints = self.align_waypoints_to_surface(raw_waypoints, contact_offset_frame, normal_offset)
            rospy.loginfo("Trajectory aligned with legacy contact calibration. Starting velocity servo drawing...")

        rate_hz = rospy.get_param("~servo_rate", 40)
        rate = rospy.Rate(rate_hz)
        dt = 1.0 / float(rate_hz)

        self.state = FREE_SPACE
        self.state_counter = 0
        contact_locked = False
        draw_force_window = []
        draw_window_size = rospy.get_param("~draw_force_window_size", 4)
        k_pos = rospy.get_param("~position_gain", 1.2)
        xy_speed_limit = rospy.get_param("~xy_speed_limit", 0.06)
        free_z_speed_limit = rospy.get_param("~free_z_speed_limit", 0.015)
        arrival_tolerance = rospy.get_param("~arrival_tolerance", 0.005)

        for i, waypoint in enumerate(waypoints):
            if rospy.is_shutdown():
                break

            # Keep function call for future orientation-aware extensions.
            get_orientation_for_normal(waypoint["nx"], waypoint["ny"], waypoint["nz"])

            target_x = waypoint["x"]
            target_y = waypoint["y"]
            stuck_count = 0
            prev_servo_x = self.current_x
            prev_servo_y = self.current_y

            while not rospy.is_shutdown():
                if waypoint["phase"] not in ["draw", "touch_down"]:
                    if self.state != FREE_SPACE:
                        self.state = FREE_SPACE
                        self.state_counter = 0

                normal = self.normalize([waypoint["nx"], waypoint["ny"], waypoint["nz"]])
                desired_axis = self.desired_pen_axis(normal)
                tip_target = np.array([target_x, target_y, waypoint["z_nominal"]], dtype=float) + self.z_offset * normal
                target = self.flange_target_from_tip_target(tip_target, desired_axis)
                current = np.array([self.current_x, self.current_y, self.current_z], dtype=float)
                error = target - current
                normal_error = float(np.dot(error, normal))
                tangent_error = error - normal_error * normal
                dist_to_target = float(np.linalg.norm(tangent_error))

                draw_force_window.append(self.filtered_fz)
                if len(draw_force_window) > draw_window_size:
                    draw_force_window.pop(0)
                fz_filtered = np.mean(draw_force_window) if len(draw_force_window) >= draw_window_size else self.filtered_fz

                pen_down = waypoint.get("pen_down", 1) == 1 or waypoint["phase"] in ["draw", "touch_down"]
                if pen_down and self.require_contact_for_pen_down:
                    contact_ready = fz_filtered >= self.draw_contact_threshold or self.state != FREE_SPACE
                    normal_ready = abs(normal_error) <= self.normal_arrival_tolerance
                    if dist_to_target < arrival_tolerance and (contact_ready or normal_ready):
                        break
                else:
                    full_distance = float(np.linalg.norm(error))
                    if full_distance < arrival_tolerance:
                        break

                if self.state == FREE_SPACE:
                    if fz_filtered > 3.5:
                        self.state_counter += 1
                        if self.state_counter >= 6:
                            self.state = SOFT_CONTACT
                            self.state_counter = 0
                            rospy.loginfo("State FREE_SPACE -> SOFT_CONTACT, Fz=%.2fN", fz_filtered)
                    else:
                        self.state_counter = 0
                elif self.state == SOFT_CONTACT:
                    if fz_filtered > 5.0:
                        self.state_counter += 1
                        if self.state_counter >= 6:
                            self.state = HARD_CONTACT
                            contact_locked = True
                            self.state_counter = 0
                            rospy.loginfo("State SOFT_CONTACT -> HARD_CONTACT, Fz=%.2fN", fz_filtered)
                    elif fz_filtered < 2.5:
                        self.state = FREE_SPACE
                        self.state_counter = 0
                        draw_force_window = []
                    else:
                        self.state_counter = 0
                elif self.state == HARD_CONTACT:
                    if self.lock_contact_during_draw and pen_down:
                        if fz_filtered < self.contact_loss_threshold:
                            self.state = SOFT_CONTACT
                            self.state_counter = 0
                            rospy.logwarn_throttle(
                                1.0,
                                "Contact force low during drawing (Fz=%.2fN). Reacquiring surface.",
                                fz_filtered,
                            )
                        else:
                            self.state_counter = 0
                    elif fz_filtered < 3.5:
                        self.state_counter += 1
                        if self.state_counter >= 8:
                            self.state = SOFT_CONTACT
                            self.state_counter = 0
                    else:
                        self.state_counter = 0

                if waypoint["phase"] in ["draw", "touch_down"] and dist_to_target > arrival_tolerance:
                    movement = math.hypot(self.current_x - prev_servo_x, self.current_y - prev_servo_y)
                    if movement < 0.0003:
                        stuck_count += 1
                    else:
                        stuck_count = max(0, stuck_count - 1)
                else:
                    stuck_count = 0
                prev_servo_x = self.current_x
                prev_servo_y = self.current_y

                if self.state == HARD_CONTACT and stuck_count >= 8:
                    self.target_force = max(2.5, self.base_target_force - 0.44 * (stuck_count - 7))
                    if stuck_count % 8 == 0:
                        rospy.logwarn("Possible tool sticking. Reducing target force to %.2fN", self.target_force)
                else:
                    self.target_force = self.base_target_force

                _, v_z_comp = self.update_force_control(fz_filtered, self.state, dt)

                cmd = TwistCommand()
                cmd.reference_frame = 3
                cmd.duration = 0
                tangent_velocity = k_pos * tangent_error
                tangent_norm = np.linalg.norm(tangent_velocity)
                if tangent_norm > xy_speed_limit:
                    tangent_velocity = tangent_velocity / tangent_norm * xy_speed_limit

                if self.state == FREE_SPACE:
                    if self.lock_contact_during_draw and pen_down and contact_locked:
                        normal_velocity = -self.contact_reacquire_speed * normal
                    else:
                        normal_velocity = np.clip(k_pos * normal_error, -free_z_speed_limit, free_z_speed_limit) * normal
                elif self.state == SOFT_CONTACT:
                    speed = self.contact_reacquire_speed if self.lock_contact_during_draw and pen_down else 0.002
                    normal_velocity = -speed * normal
                elif self.state == HARD_CONTACT:
                    normal_velocity = v_z_comp * normal
                else:
                    normal_velocity = np.zeros(3)

                velocity = tangent_velocity + normal_velocity
                cmd.twist.linear_x = velocity[0]
                cmd.twist.linear_y = velocity[1]
                cmd.twist.linear_z = velocity[2]

                angular_velocity = self.orientation_velocity(normal)
                cmd.twist.angular_x = angular_velocity[0]
                cmd.twist.angular_y = angular_velocity[1]
                cmd.twist.angular_z = angular_velocity[2]
                self.vel_pub.publish(cmd)
                rate.sleep()

            rospy.loginfo(
                "Waypoint %d/%d state=%d Fz=%.2fN z_offset=%.4fm",
                i + 1,
                len(waypoints),
                self.state,
                self.filtered_fz,
                self.z_offset,
            )

        rospy.loginfo("Drawing path finished. Pausing, then lifting tool.")
        self.publish_stop(count=40, sleep_s=0.025)

        lift_cmd = TwistCommand()
        lift_cmd.reference_frame = 3
        lift_cmd.twist.linear_z = rospy.get_param("~lift_speed", 0.03)
        lift_time = rospy.get_param("~lift_time", 1.0)
        lift_count = int(rate_hz * lift_time)
        for _ in range(lift_count):
            if rospy.is_shutdown():
                break
            self.vel_pub.publish(lift_cmd)
            rospy.sleep(dt)

        self.publish_stop(count=15, sleep_s=0.01)
        if self.move_group is not None:
            self.move_group.stop()
        rospy.loginfo("Auto contact drawing complete.")


def main():
    if not rospy.core.is_initialized():
        rospy.init_node("auto_contact_draw", anonymous=True)

    csv_file = rospy.get_param("~csv_file", "")
    if not csv_file:
        for arg in sys.argv[1:]:
            if ":=" in arg or arg.startswith("__"):
                continue
            csv_file = arg
            break
    if not csv_file:
        rospy.logerr("Missing csv_file. Use roslaunch ... csv_file:=/path/to/trajectory.csv")
        sys.exit(1)

    drawer = AutoContactDrawer()
    drawer.execute_and_draw(csv_file)


if __name__ == "__main__":
    try:
        main()
    except rospy.ROSInterruptException:
        pass
