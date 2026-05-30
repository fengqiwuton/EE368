#!/usr/bin/env python3
import os
import sys
import time

import actionlib
import moveit_commander
import moveit_msgs.msg
import numpy as np
import rospy
from control_msgs.msg import FollowJointTrajectoryAction, FollowJointTrajectoryGoal
from geometry_msgs.msg import Pose, PoseStamped
from sensor_msgs.msg import JointState
from tf.transformations import quaternion_from_matrix, quaternion_matrix
from trajectory_msgs.msg import JointTrajectoryPoint


class ProjectedSurfacePainter:
    """Project a 2D drawing path onto a cuboid surface and execute it with MoveIt."""

    def __init__(self):
        moveit_commander.roscpp_initialize(sys.argv)
        rospy.init_node("projected_surface_paint")

        self.latest_marker_pose = None
        rospy.Subscriber("/aruco_pose", PoseStamped, self.marker_pose_callback)

        ns = rospy.get_namespace()
        self.robot = moveit_commander.RobotCommander("robot_description")
        self.scene = moveit_commander.PlanningSceneInterface(ns=ns)
        self.arm_group = moveit_commander.MoveGroupCommander("arm", ns=ns)
        self.display_trajectory_publisher = rospy.Publisher(
            ns + "move_group/display_planned_path",
            moveit_msgs.msg.DisplayTrajectory,
            queue_size=20,
        )

        self.arm_group.set_planning_time(rospy.get_param("~planning_time", 10.0))
        self.arm_group.set_num_planning_attempts(rospy.get_param("~planning_attempts", 5))
        self.arm_group.set_max_velocity_scaling_factor(rospy.get_param("~velocity_scale", 0.15))
        self.arm_group.set_max_acceleration_scaling_factor(rospy.get_param("~acceleration_scale", 0.15))

        self.dry_run = rospy.get_param("~dry_run", True)
        self.use_marker = rospy.get_param("~use_marker", True)
        self.robot_name = rospy.get_param("~robot_name", "my_gen3_lite")
        self.execution_mode = rospy.get_param("~execution_mode", "controller")
        self.handeye_matrix = self.load_handeye_matrix()

    def marker_pose_callback(self, msg):
        self.latest_marker_pose = msg.pose

    def load_handeye_matrix(self):
        matrix_file = rospy.get_param("~handeye_matrix_file", "handeye_matrix.npy")
        if os.path.exists(matrix_file):
            matrix = np.load(matrix_file)
            rospy.loginfo("Loaded hand-eye matrix from %s", matrix_file)
            return matrix

        values = rospy.get_param("~handeye_matrix", None)
        if values is not None:
            matrix = np.array(values, dtype=float).reshape(4, 4)
            rospy.loginfo("Loaded hand-eye matrix from ROS parameter")
            return matrix

        rospy.logwarn("No hand-eye matrix found. Using identity matrix for testing only.")
        return np.eye(4)

    @staticmethod
    def pose_to_matrix(pose):
        matrix = np.eye(4)
        matrix[0, 3] = pose.position.x
        matrix[1, 3] = pose.position.y
        matrix[2, 3] = pose.position.z
        q = [pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w]
        matrix[:3, :3] = quaternion_matrix(q)[:3, :3]
        return matrix

    @staticmethod
    def normalize(vector):
        vector = np.array(vector, dtype=float)
        norm = np.linalg.norm(vector)
        if norm < 1e-9:
            raise ValueError("zero-length vector")
        return vector / norm

    def get_object_to_base_transform(self):
        if not self.use_marker:
            matrix = np.eye(4)
            dims = np.array(rospy.get_param("~object_dimensions", [0.10, 0.08, 0.06]), dtype=float)
            if rospy.get_param("~use_current_pose_as_object", True):
                current = self.arm_group.get_current_pose().pose
                tool_offset = float(rospy.get_param("~tool_offset", 0.003))
                matrix[:3, 3] = np.array(
                    [
                        current.position.x,
                        current.position.y,
                        current.position.z - dims[2] / 2.0 - tool_offset,
                    ],
                    dtype=float,
                )
                rospy.loginfo(
                    "Using current tool pose to place test object at x=%.3f y=%.3f z=%.3f",
                    matrix[0, 3],
                    matrix[1, 3],
                    matrix[2, 3],
                )
            else:
                xyz = rospy.get_param("~object_origin_xyz", [0.35, 0.0, 0.12])
                matrix[:3, 3] = np.array(xyz, dtype=float)
            return matrix

        start_time = time.time()
        timeout = rospy.get_param("~marker_timeout", 5.0)
        self.latest_marker_pose = None
        rospy.loginfo("Waiting for /aruco_pose. Marker is treated as the cuboid top-face frame.")
        while self.latest_marker_pose is None and not rospy.is_shutdown():
            if time.time() - start_time > timeout:
                raise RuntimeError("Timed out waiting for /aruco_pose")
            rospy.sleep(0.05)

        current_effector_pose = self.arm_group.get_current_pose().pose
        t_base_effector = self.pose_to_matrix(current_effector_pose)
        t_camera_marker = self.pose_to_matrix(self.latest_marker_pose)
        t_base_marker = t_base_effector @ self.handeye_matrix @ t_camera_marker

        object_offset = np.eye(4)
        object_offset[:3, 3] = np.array(rospy.get_param("~object_offset_xyz", [0.0, 0.0, 0.0]), dtype=float)
        return t_base_marker @ object_offset

    def generate_projection_pattern(self):
        pattern = rospy.get_param("~pattern", "raster")
        width = float(rospy.get_param("~pattern_width", 0.08))
        height = float(rospy.get_param("~pattern_height", 0.08))
        step = float(rospy.get_param("~pattern_step", 0.01))

        points = []
        if pattern == "raster":
            ys = np.arange(-height / 2.0, height / 2.0 + step * 0.5, step)
            xs_forward = np.arange(-width / 2.0, width / 2.0 + step * 0.5, step)
            for row, y in enumerate(ys):
                xs = xs_forward if row % 2 == 0 else xs_forward[::-1]
                for x in xs:
                    points.append(np.array([x, y], dtype=float))
        elif pattern == "circle":
            radius = min(width, height) / 2.0
            count = max(16, int(2.0 * np.pi * radius / step))
            for i in range(count + 1):
                theta = 2.0 * np.pi * i / count
                points.append(np.array([radius * np.cos(theta), radius * np.sin(theta)], dtype=float))
        else:
            raise RuntimeError("Unsupported projection pattern: %s" % pattern)

        return points

    @staticmethod
    def intersect_ray_box(origin, direction, box_min, box_max):
        t_min = -np.inf
        t_max = np.inf
        hit_axis = 0

        for axis in range(3):
            if abs(direction[axis]) < 1e-9:
                if origin[axis] < box_min[axis] or origin[axis] > box_max[axis]:
                    return None, None
                continue

            t1 = (box_min[axis] - origin[axis]) / direction[axis]
            t2 = (box_max[axis] - origin[axis]) / direction[axis]
            near_t = min(t1, t2)
            far_t = max(t1, t2)
            if near_t > t_min:
                t_min = near_t
                hit_axis = axis
            t_max = min(t_max, far_t)
            if t_min > t_max:
                return None, None

        if t_max < 0:
            return None, None

        t_hit = t_min if t_min >= 0 else t_max
        hit = origin + t_hit * direction

        normal = np.zeros(3)
        center = 0.5 * (box_min + box_max)
        normal[hit_axis] = 1.0 if hit[hit_axis] > center[hit_axis] else -1.0
        return hit, normal

    def face_point_and_normal(self, uv, dims, face_name):
        x_half, y_half, z_half = dims[0] / 2.0, dims[1] / 2.0, dims[2] / 2.0
        u, v = uv[0], uv[1]

        if face_name == "top":
            return np.array([u, v, 0.0]), np.array([0.0, 0.0, 1.0])
        if face_name == "bottom":
            return np.array([u, v, -dims[2]]), np.array([0.0, 0.0, -1.0])
        if face_name == "front":
            return np.array([u, -y_half, -z_half + v]), np.array([0.0, -1.0, 0.0])
        if face_name == "back":
            return np.array([u, y_half, -z_half + v]), np.array([0.0, 1.0, 0.0])
        if face_name == "left":
            return np.array([-x_half, u, -z_half + v]), np.array([-1.0, 0.0, 0.0])
        if face_name == "right":
            return np.array([x_half, u, -z_half + v]), np.array([1.0, 0.0, 0.0])

        raise RuntimeError("Unsupported draw_face: %s" % face_name)

    def project_pattern_to_cuboid(self):
        dims = np.array(rospy.get_param("~object_dimensions", [0.10, 0.08, 0.06]), dtype=float)
        face_name = rospy.get_param("~draw_face", "top").lower()

        points = []
        normals = []
        for uv in self.generate_projection_pattern():
            point, normal = self.face_point_and_normal(uv, dims, face_name)
            points.append(point)
            normals.append(normal)

        if not points:
            raise RuntimeError("Projection produced no surface points. Check object size and projection parameters.")

        rospy.loginfo("Generated %d waypoints on cuboid '%s' face", len(points), face_name)
        return points, normals

    def pose_from_surface_point(self, point_base, normal_base):
        tool_offset = float(rospy.get_param("~tool_offset", 0.003))
        use_surface_normals = rospy.get_param("~use_surface_normals", False)
        point_base = np.array(point_base, dtype=float)
        normal_base = self.normalize(normal_base)

        pose = Pose()
        contact_free_point = point_base + tool_offset * normal_base
        pose.position.x = contact_free_point[0]
        pose.position.y = contact_free_point[1]
        pose.position.z = contact_free_point[2]

        if use_surface_normals:
            # Align tool local -Z with the outward surface normal.
            z_axis = -normal_base
            reference = np.array([1.0, 0.0, 0.0])
            if abs(np.dot(reference, z_axis)) > 0.9:
                reference = np.array([0.0, 1.0, 0.0])
            y_axis = self.normalize(np.cross(z_axis, reference))
            x_axis = self.normalize(np.cross(y_axis, z_axis))

            matrix = np.eye(4)
            matrix[:3, 0] = x_axis
            matrix[:3, 1] = y_axis
            matrix[:3, 2] = z_axis
            q = quaternion_from_matrix(matrix)
        else:
            q = rospy.get_param("~tool_orientation_xyzw", [0.0, 1.0, 0.0, 0.0])
        pose.orientation.x = q[0]
        pose.orientation.y = q[1]
        pose.orientation.z = q[2]
        pose.orientation.w = q[3]
        return pose

    def build_waypoints(self):
        t_base_object = self.get_object_to_base_transform()
        points_object, normals_object = self.project_pattern_to_cuboid()

        waypoints = []
        rotation = t_base_object[:3, :3]
        for point_object, normal_object in zip(points_object, normals_object):
            point_base = (t_base_object @ np.array([point_object[0], point_object[1], point_object[2], 1.0]))[:3]
            normal_base = rotation @ normal_object
            waypoints.append(self.pose_from_surface_point(point_base, normal_base))
        return waypoints

    def execute_plan_via_controller(self, plan):
        traj = plan.joint_trajectory
        if not traj.points:
            rospy.logerr("Plan has no trajectory points.")
            return False

        joint_states_topic = rospy.get_param("~joint_states_topic", f"/{self.robot_name}/joint_states")
        action_name = rospy.get_param(
            "~follow_joint_trajectory_action",
            f"/{self.robot_name}/gen3_lite_joint_trajectory_controller/follow_joint_trajectory",
        )

        current_state = rospy.wait_for_message(joint_states_topic, JointState, timeout=5.0)
        current_by_name = dict(zip(current_state.name, current_state.position))
        current_positions = [current_by_name[name] for name in traj.joint_names]

        controller_mode = rospy.get_param("~controller_mode", "sequential")
        if controller_mode == "final_point":
            source_points = [traj.points[-1]]
        else:
            source_points = traj.points

        first = JointTrajectoryPoint()
        first.positions = current_positions
        first.time_from_start = rospy.Duration(0.2)

        adjusted_points = [first]
        min_dt = float(rospy.get_param("~min_point_dt", 0.4))
        last_time = 0.2
        for point in source_points:
            next_point = JointTrajectoryPoint()
            next_point.positions = point.positions
            last_time = last_time + min_dt
            next_point.time_from_start = rospy.Duration(last_time)
            adjusted_points.append(next_point)
        traj.points = adjusted_points

        goal = FollowJointTrajectoryGoal()
        goal.trajectory = traj
        goal.goal_time_tolerance = rospy.Duration(1.0)

        client = actionlib.SimpleActionClient(action_name, FollowJointTrajectoryAction)
        rospy.loginfo("Waiting for action server %s", action_name)
        if not client.wait_for_server(rospy.Duration(10.0)):
            rospy.logerr("Action server not available.")
            return False

        if controller_mode == "sequential":
            rospy.loginfo("Sending projected trajectory as sequential two-point goals (%d segments).", len(traj.points))
            current_positions = first.positions
            for i, point in enumerate(traj.points):
                segment = plan.joint_trajectory
                segment.points = []

                segment_start = JointTrajectoryPoint()
                segment_start.positions = current_positions
                segment_start.time_from_start = rospy.Duration(0.2)
                segment.points.append(segment_start)

                segment_goal = JointTrajectoryPoint()
                segment_goal.positions = point.positions
                segment_goal.time_from_start = rospy.Duration(min_dt + 0.2)
                segment.points.append(segment_goal)

                goal = FollowJointTrajectoryGoal()
                goal.trajectory = segment
                goal.goal_time_tolerance = rospy.Duration(1.0)
                client.send_goal(goal)
                if not client.wait_for_result(rospy.Duration(min_dt + 5.0)):
                    client.cancel_goal()
                    rospy.logerr("Segment %d/%d timed out.", i + 1, len(traj.points))
                    return False
                state = client.get_state()
                if state != actionlib.GoalStatus.SUCCEEDED:
                    rospy.logerr("Segment %d/%d failed: state=%d result=%s", i + 1, len(traj.points), state, client.get_result())
                    return False
                current_positions = point.positions
            rospy.loginfo("Sequential projected trajectory execution SUCCESS")
            return True

        rospy.loginfo(
            "Sending projected trajectory directly to controller (%d points, %.2fs total, mode=%s).",
            len(traj.points),
            traj.points[-1].time_from_start.to_sec(),
            controller_mode,
        )
        client.send_goal(goal)
        timeout = rospy.Duration(max(10.0, traj.points[-1].time_from_start.to_sec() + 5.0))
        if not client.wait_for_result(timeout):
            client.cancel_goal()
            rospy.logerr("Controller execution timed out.")
            return False

        rospy.loginfo("Controller action state=%d result=%s", client.get_state(), client.get_result())
        return client.get_state() == actionlib.GoalStatus.SUCCEEDED

    def execute(self):
        if rospy.get_param("~go_home_first", True):
            rospy.loginfo("Moving to named target home...")
            self.arm_group.set_named_target("home")
            self.arm_group.go(wait=True)

        waypoints = self.build_waypoints()
        if rospy.get_param("~move_to_start_first", True):
            rospy.loginfo("Moving to projected trajectory start pose...")
            self.arm_group.set_pose_target(waypoints[0])
            if not self.arm_group.go(wait=True):
                rospy.logwarn("Failed to reach start pose before Cartesian planning.")
                if rospy.get_param("~require_start_pose", True):
                    self.arm_group.clear_pose_targets()
                    return False
            self.arm_group.stop()
            self.arm_group.clear_pose_targets()
            rospy.sleep(0.5)

        rospy.loginfo("Planning projected surface trajectory with %d waypoints...", len(waypoints))
        self.arm_group.set_start_state_to_current_state()
        plan, fraction = self.arm_group.compute_cartesian_path(
            waypoints,
            float(rospy.get_param("~eef_step", 0.004)),
            bool(rospy.get_param("~avoid_collisions", True)),
        )

        rospy.loginfo("Cartesian path planning fraction: %.2f%%", fraction * 100.0)
        if fraction < float(rospy.get_param("~min_plan_fraction", 0.85)):
            rospy.logwarn("Planning fraction is too low; trajectory will not execute.")
            return False

        if self.dry_run:
            rospy.loginfo("dry_run=true, planned trajectory was not executed.")
            return True

        if self.execution_mode == "controller":
            rospy.loginfo("Executing projected trajectory through controller action...")
            return self.execute_plan_via_controller(plan)

        rospy.loginfo("Executing projected trajectory through MoveIt...")
        return self.arm_group.execute(plan, wait=True)


def main():
    try:
        painter = ProjectedSurfacePainter()
        ok = painter.execute()
        if not ok:
            rospy.logerr("Projected surface painting failed.")
    except Exception as exc:
        rospy.logerr("Projected surface painting error: %s", exc)
    finally:
        moveit_commander.roscpp_shutdown()


if __name__ == "__main__":
    main()
