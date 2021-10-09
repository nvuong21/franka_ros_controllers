#!/usr/bin/env python
import rospy
import actionlib
from franka_msgs.msg import ErrorRecoveryAction, ErrorRecoveryGoal

if __name__ == "__main__":
    rospy.init_node("error_recovery")
    client = actionlib.SimpleActionClient(
        "/franka_control/error_recovery", ErrorRecoveryAction
    )
    client.wait_for_server()
    goal = ErrorRecoveryGoal()
    client.send_goal(goal)
    client.wait_for_result()
