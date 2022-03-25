#!/usr/bin/env python2.7
import numpy as np
import rospy
import time
from franka_cartesian_controller import motion_generator
from franka_cartesian_controller import transform_util as T
import open3d as o3d
import cv2

# import Gripper_Action_Client as G

import visionUtils_V2 as v

def main():
    robot = motion_generator.MotionGenerator(verbose="debug")

    #close the gripper
    try:
        #rospy.init_node('grasp_client')
        result = robot.grasp(width=0.2)  #close: 0.058, open: 0.2
        if result:
            rospy.loginfo("Goal execution Done!")

    except rospy.ROSInterruptException:
        rospy.loginfo("testing finished")

if __name__=="__main__":
    main()