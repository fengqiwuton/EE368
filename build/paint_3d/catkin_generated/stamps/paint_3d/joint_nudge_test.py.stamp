#!/usr/bin/env python3
import sys

import actionlib
import rospy
from control_msgs.msg import FollowJointTrajectoryAction, FollowJointTrajectoryGoal
from sensor_msgs.msg import JointState
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint


def main():
    rospy.init_node("joint_nudge_test")

    robot_name = rospy.get_param("~robot_name", "my_gen3_lite")
    joint_states_topic = rospy.get_param("~joint_states_topic", f"/{robot_name}/joint_states")
    action_name = rospy.get_param(
        "~follow_joint_trajectory_action",
        f"/{robot_name}/gen3_lite_joint_trajectory_controller/follow_joint_trajectory",
    )
    joint_index = int(rospy.get_param("~joint_index", 0))
    delta = float(rospy.get_param("~delta", 0.02))
    duration = float(rospy.get_param("~duration", 4.0))
    dry_run = rospy.get_param("~dry_run", True)

    rospy.loginfo("Waiting for current joint state on %s", joint_states_topic)
    state = rospy.wait_for_message(joint_states_topic, JointState, timeout=5.0)
    names = list(state.name[:6])
    positions = list(state.position[:6])

    if len(names) < 6 or len(positions) < 6:
        rospy.logerr("Expected at least 6 joints, got names=%d positions=%d", len(names), len(positions))
        return

    target = positions[:]
    target[joint_index] += delta

    rospy.loginfo("Joint names: %s", names)
    rospy.loginfo("Current positions: %s", ["%.4f" % p for p in positions])
    rospy.loginfo("Target positions:  %s", ["%.4f" % p for p in target])

    traj = JointTrajectory()
    traj.joint_names = names

    start = JointTrajectoryPoint()
    start.positions = positions
    start.time_from_start = rospy.Duration(0.2)
    traj.points.append(start)

    point = JointTrajectoryPoint()
    point.positions = target
    point.time_from_start = rospy.Duration(duration)
    traj.points.append(point)

    goal = FollowJointTrajectoryGoal()
    goal.trajectory = traj
    goal.goal_time_tolerance = rospy.Duration(1.0)

    if dry_run:
        rospy.loginfo("dry_run=true, goal was not sent.")
        return

    client = actionlib.SimpleActionClient(action_name, FollowJointTrajectoryAction)
    rospy.loginfo("Waiting for action server %s", action_name)
    if not client.wait_for_server(rospy.Duration(10.0)):
        rospy.logerr("Action server not available.")
        return

    rospy.loginfo("Sending joint nudge goal...")
    client.send_goal(goal)
    if not client.wait_for_result(rospy.Duration(duration + 5.0)):
        client.cancel_goal()
        rospy.logerr("Joint nudge timed out.")
        return

    rospy.loginfo("Action state=%d result=%s", client.get_state(), client.get_result())


if __name__ == "__main__":
    try:
        main()
    except Exception as exc:
        rospy.logerr("joint_nudge_test failed: %s", exc)
        sys.exit(1)
