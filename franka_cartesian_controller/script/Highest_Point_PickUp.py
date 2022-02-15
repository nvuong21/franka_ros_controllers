#!/usr/bin/env python
import numpy as np
import time
from franka_cartesian_controller import motion_generator
from franka_cartesian_controller import transform_util as T
#from franka_ros import franka_gripper

#figure out:
TASK_FRAME_POS = (0.0, 0.0, 0.0)
TASK_FRAME_QUAT = (1.0, 0, 0, 0)

length_gripper_finger = 0.045                           #in metres, verify again

def main():
    robot = motion_generator.MotionGenerator(verbose="debug")

    print("end-effector position before {}".format(robot.eef_pos))

    #go to a starting position
    robot.move_to_pose_request(
        target_pos=[0.306725, 0.000161307, 0.463166],
        target_quat=[0, 1, 0, 0.0],
        linear_speed=0.05,
        rotation_speed=0.5,
    )

    time.sleep(0.2)

    #get data from camera
    highest_point_pos = [0.306725, 0.000161307, 0.463166] #get from camera
    d = 0                                                 #distance between table and highest point 
    z = highest_point_pos[2]

    #calculate grasp pose
    grasp_quat = [0, 1, 0, 0.0]                           #aligning z axis with veritcal axis at highest point and horizontal plane as xy plane
    
    if d <= length_gripper_finger/2:
        z = z + length_gripper_finger/2 - d + 0.002       #offset is 2 mm
    elif d <= length_gripper_finger:
        z = z + d - length_gripper_finger/2 + 0.002
    else:
        z = z + 0.002
    
    grasp_pos = highest_point_pos
    grasp_pos[2] = z

    #move to grasp pose
    robot.move_to_pose_request(
        target_pos = grasp_pos,
        target_quat = grasp_quat,
        linear_speed=0.05,
        rotation_speed=0.5,
    )

    #close the gripper


    #lift it up
    robot.move_to_contact_request(
        direction=[0, 0, 1, 0, 0, 0],
        speed=0.005,
        max_duration=20,
        force_thresh=60,
        kp=[100, 100, 200, 0, 0, 0],
    )


    #open gripper


    #return to starting position
    robot.move_to_pose_request(
        target_pos=[0.306725, 0.000161307, 0.463166],
        target_quat=[0, 1, 0, 0.0],
        linear_speed=0.3,
        rotation_speed=1.5,
    )

if __name__=="__main__":
    main()