#!/usr/bin/env python3
import sys

import actionlib
import moveit_commander
import rospy
from control_msgs.msg import FollowJointTrajectoryAction, FollowJointTrajectoryGoal
from geometry_msgs.msg import Pose
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectoryPoint


def execute_plan_via_controller(plan, arm_group):
    robot_name = rospy.get_param("~robot_name", "my_gen3_lite")
    action_name = rospy.get_param(
        "~follow_joint_trajectory_action",
        f"/{robot_name}/gen3_lite_joint_trajectory_controller/follow_joint_trajectory",
    )
    joint_states_topic = rospy.get_param("~joint_states_topic", f"/{robot_name}/joint_states")

    traj = plan.joint_trajectory
    if not traj.points:
        rospy.logerr("Plan has no trajectory points.")
        return False

    current_state = rospy.wait_for_message(joint_states_topic, JointState, timeout=5.0)
    current_by_name = dict(zip(current_state.name, current_state.position))
    current_positions = [current_by_name[name] for name in traj.joint_names]

    first = JointTrajectoryPoint()
    first.positions = current_positions
    first.time_from_start = rospy.Duration(0.2)

    adjusted_points = [first]
    min_dt = float(rospy.get_param("~min_point_dt", 0.4))
    last_time = 0.2
    for i, point in enumerate(traj.points):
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

    rospy.loginfo(
        "Sending planned trajectory directly to controller (%d points, %.2fs total).",
        len(traj.points),
        traj.points[-1].time_from_start.to_sec(),
    )
    client.send_goal(goal)
    timeout = rospy.Duration(max(10.0, traj.points[-1].time_from_start.to_sec() + 5.0))
    if not client.wait_for_result(timeout):
        client.cancel_goal()
        rospy.logerr("Controller execution timed out.")
        return False

    rospy.loginfo("Controller action state=%d result=%s", client.get_state(), client.get_result())
    return client.get_state() == actionlib.GoalStatus.SUCCEEDED


def main():
    moveit_commander.roscpp_initialize(sys.argv)
    rospy.init_node("minimal_motion_test", anonymous=True)

    arm_group = moveit_commander.MoveGroupCommander("arm")
    arm_group.set_planning_time(rospy.get_param("~planning_time", 10.0))
    arm_group.set_num_planning_attempts(rospy.get_param("~planning_attempts", 5))
    arm_group.set_max_velocity_scaling_factor(rospy.get_param("~velocity_scale", 0.1))
    arm_group.set_max_acceleration_scaling_factor(rospy.get_param("~acceleration_scale", 0.1))

    if rospy.get_param("~go_home_first", False):
        rospy.loginfo("Moving to home position...")
        arm_group.set_named_target("home")
        if not arm_group.go(wait=True):
            rospy.logwarn("Failed to reach home. Continuing from current pose.")
        arm_group.stop()
        arm_group.clear_pose_targets()
        rospy.sleep(1.0)

    current_pose = arm_group.get_current_pose().pose
    dz = rospy.get_param("~delta_z", -0.01)
    dry_run = rospy.get_param("~dry_run", False)
    execution_mode = rospy.get_param("~execution_mode", "controller")

    rospy.loginfo(
        "Current pose: x=%.4f y=%.4f z=%.4f",
        current_pose.position.x,
        current_pose.position.y,
        current_pose.position.z,
    )

    target_pose = Pose()
    target_pose.position.x = current_pose.position.x
    target_pose.position.y = current_pose.position.y
    target_pose.position.z = current_pose.position.z + dz
    target_pose.orientation = current_pose.orientation

    arm_group.set_start_state_to_current_state()
    arm_group.set_pose_target(target_pose)
    rospy.loginfo("Planning Cartesian z motion dz=%.3f m...", dz)
    plan_result = arm_group.plan()

    if isinstance(plan_result, tuple):
        plan_success = bool(plan_result[0])
        plan = plan_result[1]
    else:
        plan = plan_result
        plan_success = bool(plan and plan.joint_trajectory.points)

    if not plan_success:
        rospy.logwarn("Planning failed for minimal z motion.")
        arm_group.clear_pose_targets()
        moveit_commander.roscpp_shutdown()
        return

    if dry_run:
        rospy.loginfo("dry_run=true, minimal motion was planned but not executed.")
    elif execution_mode == "controller":
        rospy.loginfo("Executing minimal z motion through controller action...")
        if execute_plan_via_controller(plan, arm_group):
            rospy.loginfo("Minimal motion success.")
        else:
            rospy.logwarn("Minimal motion execution failed.")
    else:
        rospy.loginfo("Executing minimal z motion through MoveIt...")
        if arm_group.execute(plan, wait=True):
            rospy.loginfo("Minimal motion success.")
        else:
            rospy.logwarn("Minimal motion execution failed.")

    arm_group.stop()
    arm_group.clear_pose_targets()
    moveit_commander.roscpp_shutdown()


if __name__ == "__main__":
    main()
