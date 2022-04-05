#!/usr/bin/env python
import numpy as np
import rospy
import time
from franka_cartesian_controller import motion_generator
from franka_cartesian_controller import transform_util as T
import open3d as o3d
import cv2

import Gripper_Action_Client as G

import visionUtils_V2 as v

def main():
    robot = motion_generator.MotionGenerator(verbose="debug")

    #go to a starting position
    robot.move_to_pose_request(
        target_pos=[0.306725, 0.000161307, 0.463166],
        target_quat=[0, 1, 0, 0.0],
        linear_speed=0.05,
        rotation_speed=0.5,
        max_duration = 15
    )

    #check if gripper is open

    # time.sleep(0.2)


    #get data from camera

    #get coordinates of corner

    #get table height
    # for now z = 0.247166

    #rotate gripper 45 deg do that it can hook

    #go to a point 45 deg, 10 mm away from corner at table height

    #move to corner point
    # robot.move_to_contact_request(
    #     direction=[0, 0, 1, 0, 0, 0],
    #     speed=0.005, #0.005
    #     max_duration=5, #5
    #     force_thresh=60,
    #     kp=[100, 100, 200, 0, 0, 0],
    # )

    #Experiment:
    robot.move_to_pose_request(
        target_pos=[0.506725, 0.000161307, 0.247166],
        target_quat=[0, 1, 0, 0.0],
        linear_speed=0.05,
        rotation_speed=0.5,
        max_duration=10,
    )

    #close the gripper
    try:
        result = G.grasp_client(width=0.058)
        if result:
            rospy.loginfo("Goal execution Done!")

    except rospy.ROSInterruptException:
        rospy.loginfo("testing finished")

    #pick up
    robot.move_to_contact_request(
        direction=[0, 0, 1, 0, 0, 0],
        speed=0.02, #0.005
        max_duration=20,
        force_thresh=60,
        kp=[100, 100, 200, 0, 0, 0],
    )

if __name__=="__main__":
    main()