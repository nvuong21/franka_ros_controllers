#!/usr/bin/env python
import numpy as np
import rospy
import time
from franka_cartesian_controller import motion_generator
from franka_cartesian_controller import common
from franka_cartesian_controller import transform_util as T
import newVisionTech as nv
#robot = motion_generator.MotionGenerator(verbose="debug")

def highest_pt_pickup(robot, highest_point_pos_mm, towel_coeffs, length_gripper_finger = 0.065):
    highest_point_pos = []
    for coordinates_xyz_1 in highest_point_pos_mm:
        highest_point_pos.append(coordinates_xyz_1/1000)
    print(highest_point_pos)
    #planeZmaxIn_mm = (-1*((towel_coeffs[0]*highest_point_pos[0])+(towel_coeffs[1]*highest_point_pos[1])+(towel_coeffs[3])))/(towel_coeffs[2])
    z = highest_point_pos[2]
    #d = z - planeZmaxIn_mm/1000      #distance between table and highest point 
    d = nv.get_perp_distance_from_plane(highest_point_pos_mm,towel_coeffs)/1000


    #calculate grasp pose RECHECK
    current_quat=robot.eef_quat
    grasp_quat=T.rotate_quat(current_quat, np.array([0,0,1])*(-np.pi/2)) #aligning z axis with veritcal axis at highest point and horizontal plane as xy plane
    
    
    if d <= length_gripper_finger/2:
        z = z + length_gripper_finger/2 - d + 0.002       #offset is 2 mm
    elif d <= length_gripper_finger:
        z = z + d - length_gripper_finger/2 + 0.002
    else:
        z = z + 0.02
    
    grasp_pos = highest_point_pos
    above_pos = grasp_pos
    above_pos[2] += 0.03
    grasp_pos[2] = z
    print("grasp pose is {}".format(grasp_pos))
    #move to grasp pose

    robot.move_to_pose_request(
        target_pos = above_pos,
        target_quat = grasp_quat,
        linear_speed=0.05,
        rotation_speed=0.5,
        max_duration = 15
    )

    robot.move_to_pose_request(
        target_pos = grasp_pos,
        target_quat = grasp_quat,
        linear_speed=0.05,
        rotation_speed=0.5,
        max_duration = 15
    )

    #close the gripper
    try:
        result = robot.grasp(width=0.058)  #close: 0.058, open: 0.2
        if result:
            rospy.loginfo("Goal execution Done!")

    except rospy.ROSInterruptException:
        rospy.loginfo("testing finished")


    #lift it up
    lift_pos = grasp_pos
    lift_pos[2] += 0.55 - d
    robot.move_to_pose_request(
        target_pos = lift_pos,
        target_quat = grasp_quat,
        linear_speed=0.05,
        rotation_speed=0.5,
        max_duration = 15
    )

def remove_entanglement(robot, grasp_quat):
	orig_pos = [0.406725, 0.000161307, 0.563166]
	next_pos = orig_pos
	next_pos[1] = next_pos[1] - 0.1
	next_pos[2] = next_pos[2] + 0.1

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
	    target_pos = [0.406725, 0.000161307, 0.563166],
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
	    target_pos =[0.406725, 0.000161307, 0.563166],
	    target_quat = orig_quat,
	    linear_speed=0.1,
	    rotation_speed=0.5,
	    max_duration = 15
	)
