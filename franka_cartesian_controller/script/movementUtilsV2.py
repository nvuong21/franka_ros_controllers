#!/bin/bash/python3
#motion utils for cloth folding

import numpy
import rospy
import time

from franka_cartesian_controller import motion_generator
from franka_cartesian_controller import common
from franka_cartesian_controller import transform_util as T

START_POS = [0.105,0,0.550]
INSPECTION_POS = [0.305,0,0.600]
INIT_POS = [0.306725, 0.000161307, 0.463166]

def goToPoint(robot,point,quat=[0,1,0,0.0],linearSpeed=0.05,rotationSpeed=0.5,maxDuration=8):
    robot.move_to_pose_request(
    target_pos = point,
    target_quat = quat,
    linear_speed = linearSpeed,
    rotation_speed = rotationSpeed,
    max_duration = maxDuration
    )

def openGripper(robot):
    result = robot.grasp(width=0.2)
    if result:
        rospy.loginfo("Gripper opened")
    else:
        rospy.loginfo("gripper failed to open!")

def closeGripper(robot):
    result = robot.grasp(width=0.058)
    if result:
        rospy.loginfo("Gripper closed")
    else:
        rospy.loginfo("gripper failed to close!")

def goToStart(robot):
    goToPoint(robot,START_POS)

def remove_entanglement(robot, grasp_quat):
    orig_pos = [0.406725, 0.000161307, 0.603166]
    next_pos = orig_pos
    next_pos[1] = next_pos[1] - 0.1
    next_pos[2] = next_pos[2] + 0.1

    goToPoint(robot,orig_pos,quat=grasp_quat)

    orig_quat = grasp_quat
    next_quat = T.rotate_quat(orig_quat, np.array([1,0,0])*(-np.pi/2))

    robot.move_to_pose_request(
    target_pos = next_pos,
    target_quat = next_quat,
    linear_speed=0.1,
    rotation_speed=0.5,
    max_duration = 15
    )

    time.sleep(0.1)

    robot.move_to_pose_request(
    target_pos = [0.406725, 0.000161307, 0.603166],
    target_quat = orig_quat,
    linear_speed=0.05,
    rotation_speed=0.5,
    max_duration = 15
    )

    time.sleep(0.1)

    #next_pos = orig_pos
    next_pos[1] = next_pos[1] + 0.2
    #next_pos[2] = next_pos[2] + 0.1
    next_quat = T.rotate_quat(orig_quat, np.array([1,0,0])*(np.pi/2))

    robot.move_to_pose_request(
    target_pos = next_pos,
    target_quat = next_quat,
    linear_speed=0.05,
    rotation_speed=0.5,
    max_duration = 15
    )

    time.sleep(0.1)

    robot.move_to_pose_request(
    target_pos =[0.406725, 0.000161307, 0.603166],
    target_quat = orig_quat,
    linear_speed=0.1,
    rotation_speed=0.5,
    max_duration = 15
    )

if __name__ == '__main__':
    print("This is an import only file. Do not run.")
    raise SystemExit
