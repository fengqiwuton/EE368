#!/usr/bin/env python3
import math
import sys

import actionlib
import moveit_commander
import numpy as np
import rospy
from control_msgs.msg import FollowJointTrajectoryAction, FollowJointTrajectoryGoal
from geometry_msgs.msg import Pose
from tf.transformations import quaternion_from_euler
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint


class MoveItArm(object):
    def __init__(self):
        moveit_commander.roscpp_initialize(sys.argv)
        rospy.init_node("ik_circle_paint_node")

        self.robot = moveit_commander.RobotCommander()
        self.scene = moveit_commander.PlanningSceneInterface()
        self.arm_group = moveit_commander.MoveGroupCommander("arm")

        self.arm_group.set_planning_time(rospy.get_param("~planning_time", 10.0))
        self.arm_group.set_num_planning_attempts(rospy.get_param("~planning_attempts", 5))
        self.arm_group.set_max_velocity_scaling_factor(rospy.get_param("~velocity_scale", 0.15))
        self.arm_group.set_max_acceleration_scaling_factor(rospy.get_param("~acceleration_scale", 0.15))

        self.execution_mode = rospy.get_param("~execution_mode", "moveit")
        self.dry_run = rospy.get_param("~dry_run", False)
        rospy.sleep(1.0)

    def reach_named_position(self, target):
        self.arm_group.set_named_target(target)
        ok = self.arm_group.go(wait=True)
        self.arm_group.stop()
        self.arm_group.clear_pose_targets()
        return ok

    def compute_ik(self, pose):
        self.arm_group.set_pose_target(pose)
        plan_result = self.arm_group.plan()
        self.arm_group.clear_pose_targets()

        if isinstance(plan_result, tuple):
            success = bool(plan_result[0])
            plan = plan_result[1]
        else:
            success = bool(plan_result and plan_result.joint_trajectory.points)
            plan = plan_result

        if success and plan.joint_trajectory.points:
            return plan.joint_trajectory.points[-1].positions

        rospy.logwarn("Inverse kinematics failed for pose: %s", pose)
        return None

    def generate_circle_poses(self, center, radius=0.02, num_points=50, z_offset=0.0):
        poses = []
        for i in range(num_points + 1):
            theta = 2.0 * np.pi * i / num_points
            pose = Pose()
            pose.position.x = center[0] + radius * np.cos(theta)
            pose.position.y = center[1] + radius * np.sin(theta)
            pose.position.z = center[2] + z_offset

            q = quaternion_from_euler(0, math.pi, 0)
            pose.orientation.x = q[0]
            pose.orientation.y = q[1]
            pose.orientation.z = q[2]
            pose.orientation.w = q[3]
            poses.append(pose)
        return poses

    def generate_joint_trajectory_on_circle(self, center, radius=0.02, num_points=50, z_offset=0.0):
        joint_trajectory = []
        for pose in self.generate_circle_poses(center, radius, num_points, z_offset):
            joint_angles = self.compute_ik(pose)
            if joint_angles:
                joint_trajectory.append(joint_angles)
        return joint_trajectory

    def send_trajectory_via_action(self, joint_traj, dt=0.2):
        traj = JointTrajectory()
        traj.joint_names = self.arm_group.get_active_joints()

        current = self.arm_group.get_current_joint_values()
        first = JointTrajectoryPoint()
        first.positions = current
        first.time_from_start = rospy.Duration(0.2)
        traj.points.append(first)

        for i, q in enumerate(joint_traj):
            point = JointTrajectoryPoint()
            point.positions = q
            point.time_from_start = rospy.Duration(0.2 + (i + 1) * dt)
            traj.points.append(point)

        goal = FollowJointTrajectoryGoal()
        goal.trajectory = traj
        goal.goal_time_tolerance = rospy.Duration(1.0)

        robot_name = rospy.get_param("~robot_name", "my_gen3_lite")
        action_ns = rospy.get_param(
            "~follow_joint_trajectory_action",
            f"/{robot_name}/gen3_lite_joint_trajectory_controller/follow_joint_trajectory",
        )
        client = actionlib.SimpleActionClient(action_ns, FollowJointTrajectoryAction)
        rospy.loginfo("Waiting for %s action server...", action_ns)
        if not client.wait_for_server(rospy.Duration(10.0)):
            rospy.logerr("Action server not available: %s", action_ns)
            return False

        if self.dry_run:
            rospy.loginfo("dry_run=true, joint trajectory was not sent.")
            return True

        rospy.loginfo("Sending trajectory (%d points, dt=%.3fs)...", len(traj.points), dt)
        client.send_goal(goal)
        finished = client.wait_for_result(rospy.Duration(60.0))
        state = client.get_state()
        result = client.get_result()

        if not finished:
            client.cancel_goal()
            rospy.logerr("Trajectory execution timeout; state=%d", state)
            return False

        if state == actionlib.GoalStatus.SUCCEEDED:
            rospy.loginfo("Trajectory execution SUCCESS")
            return True

        err_code = result.error_code if result else -1
        rospy.logwarn("Trajectory ABORTED: state=%d error_code=%d", state, err_code)
        return False

    def execute_circle_with_moveit(self, t_base_marker, radius=0.02, num_points=50):
        center = t_base_marker[:3, 3]
        poses = self.generate_circle_poses(center, radius, num_points)

        rospy.loginfo("Moving to circle start pose...")
        self.arm_group.set_pose_target(poses[0])
        if not self.arm_group.go(wait=True):
            rospy.logerr("Failed to reach circle start pose.")
            self.arm_group.clear_pose_targets()
            return False
        self.arm_group.stop()
        self.arm_group.clear_pose_targets()
        rospy.sleep(0.5)

        rospy.loginfo("Planning Cartesian circle with MoveIt (%d waypoints)...", len(poses))
        plan, fraction = self.arm_group.compute_cartesian_path(
            poses,
            rospy.get_param("~eef_step", 0.003),
            rospy.get_param("~avoid_collisions", True),
        )
        rospy.loginfo("Cartesian path planning fraction: %.2f%%", fraction * 100.0)

        if fraction < rospy.get_param("~min_plan_fraction", 0.85):
            rospy.logerr("Cartesian path fraction too low; not executing.")
            return False

        if self.dry_run:
            rospy.loginfo("dry_run=true, planned circle was not executed.")
            return True

        return self.arm_group.execute(plan, wait=True)

    def draw_circle(self, t_base_marker, radius=0.02, num_points=50):
        if self.execution_mode == "action":
            center = t_base_marker[:3, 3]
            rospy.loginfo("Generating joint-space trajectory for circle...")
            joint_traj = self.generate_joint_trajectory_on_circle(center, radius, num_points)
            rospy.loginfo("Executing joint-space circular motion through action...")
            return self.send_trajectory_via_action(joint_traj, dt=rospy.get_param("~trajectory_dt", 0.2))

        rospy.loginfo("Executing circular motion through MoveIt Cartesian path...")
        return self.execute_circle_with_moveit(t_base_marker, radius, num_points)


def main():
    robot = MoveItArm()

    rospy.loginfo("Moving to home position...")
    if not robot.reach_named_position("home"):
        rospy.logerr("Failed to reach home position.")
        return

    t_base_marker = np.eye(4)
    t_base_marker[0, 3] = rospy.get_param("~circle_center_x", 0.344)
    t_base_marker[1, 3] = rospy.get_param("~circle_center_y", 0.0)
    t_base_marker[2, 3] = rospy.get_param("~circle_center_z", 0.025 + 0.049 / 2)

    rospy.loginfo("Starting circular drawing...")
    ok = robot.draw_circle(
        t_base_marker,
        radius=rospy.get_param("~circle_radius", 0.02),
        num_points=rospy.get_param("~circle_points", 50),
    )
    if not ok:
        rospy.logerr("Failed to draw circle.")


if __name__ == "__main__":
    main()
