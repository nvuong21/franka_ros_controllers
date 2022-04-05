#!/usr/bin/env python
import numpy as np
import rospy
import time
from franka_cartesian_controller import motion_generator
from franka_cartesian_controller import transform_util as T
import open3d as o3d
import cv2
import move_to_pose_example.py
import visionUtils_V2 as v
import  newVisionTech as nv

#figure out:
TASK_FRAME_POS = (0.0, 0.0, 0.0)
TASK_FRAME_QUAT = (1.0, 0, 0, 0)

length_gripper_finger = 0.065 #0.052 #0.045                           #in metres, verify again

def main():
    robot = motion_generator.MotionGenerator(verbose="debug")

    print("end-effector position before {}".format(robot.eef_pos))

    # #go to a starting position
    robot.move_to_pose_request(
        target_pos=[0.236725, 0.000161307, 0.563166],
        target_quat=[0, 1, 0, 0.0],
        linear_speed=0.05,
        rotation_speed=0.5,
        max_duration = 15
    )

    # time.sleep(0.2)
    camserial="150534"
    v.openCam("150534")
    #######################################################highest point pickup initiated#######################
    v.captureImages(serial="150534")
    raw_npArray_depthMap = v.getDepthMap(serial="150534")
    o3d.io.write_point_cloud("ridges.pcd",v.np_ArrayToO3d_PCloud(raw_npArray_depthMap))
    npArray_depthMap1 = v.pruneWorkspaceInDepthMap(raw_npArray_depthMap,290,1000,-450,350,100,460)
    print(npArray_depthMap1)
    o3d_PCloud_depthMap1 = o3d.geometry.PointCloud()
    o3d_PCloud_depthMap1.points = o3d.utility.Vector3dVector(npArray_depthMap1)
    o3d_PCloud_depthMap, ind = o3d_PCloud_depthMap1.remove_radius_outlier(nb_points = 20, radius = 50)
    v.displayPCloud(o3d_PCloud_depthMap)
    visual_check = int(input("continue?(0 to abort, 1 to proceed\n"))
    if visual_check==0:
        raise SystemExit
    #npArray_depthMap = v.o3d_PCloudToNp_array(o3d_PCloud_depthMap)
    #minMaxDict = v.getMinMaxCoords(npArray_depthMap)
    #print("printing min max dict\n")
    #print(minMaxDict)
    [planePCD, towelPCD, towel_coeffs] = v.getPlane_and_towelPCloud(o3d_PCloud_depthMap)
    v.displayPCloud(planePCD)
    v.displayPCloud(towelPCD)
    print(towel_coeffs)
    #print("getting max z for plane")
    #planeZmax = v.get_highest_point(planePCD)[2]
    #plane_npArray = v.o3d_PCloudToNp_array(planePCD)
    #planeMinMaxDict = v.getMinMaxCoords(plane_npArray)
    # print("\nprinting planeMinMaxDict\n")
    # print(planeMinMaxDict)
    # planeZmax = ((planeMinMaxDict['zMaxPoint'][2])/1000)

    print("getting maxes for towel")
    highest_point_pos_mm = v.get_highest_point(towelPCD) #[minMaxDict['zMaxPoint'][0]/1000,((minMaxDict['zMaxPoint'][1]/1000)),((minMaxDict['zMaxPoint'][2]/1000))] #get from camera
    highest_point_pos = []
    for coordinates_xyz_1 in highest_point_pos_mm:
        highest_point_pos.append(coordinates_xyz_1/1000)
    print(highest_point_pos)
    planeZmaxIn_mm = (-1*((towel_coeffs[0]*highest_point_pos[0])+(towel_coeffs[1]*highest_point_pos[1])+(towel_coeffs[3])))/(towel_coeffs[2])
    z = highest_point_pos[2]
    d = z - planeZmaxIn_mm/1000      #distance between table and highest point 
    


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
    lift_pos[2] += 0.45 - d
    robot.move_to_pose_request(
        target_pos = lift_pos,
        target_quat = grasp_quat,
        linear_speed=0.05,
        rotation_speed=0.5,
        max_duration = 15
    )

    #rotate around to remove the folds upon themselves
    print("Removing entanglement")
    remove_entanglement()
    print("Removed entanglement.")
    ###############################################################################picked up highest point###########################
    #turn 90 degs three times for the camera to take pics and find the lowest point
    rot = 0
    lowest_corner_positions_list = []
    current_lowest_h = 1000000
    lowest_h_rot_index = 0

    while (rot<2):

        #INSERT camera stuff
        lowest_h_seen, lowest_coords, current_capture_npArray = nv.get_lowest_point_while_hanging(camera_serial=camserial)
        print("lowest height currently (scene {}) is : {} at {}".format(rot,lowest_h_seen,lowest_coords))
        lowest_corner_positions_list.append(lowest_coords)
        if (lowest_h_seen<current_lowest_h):
            current_lowest_h = lowest_h_seen
            lowest_h_rot_index = rot

        current_quat=robot.eef_quat
        target_quat=T.rotate_quat(current_quat, np.array([0,0,1])*(np.pi/2))

        robot.move_to_pose_request(
            target_pos=robot.eef_pos, 
            target_quat= target_quat,
            linear_speed=0.05,
            rotation_speed=0.5,
            max_duration=10,
        )
        rot += 1
    
    #rotate to std orientation
    current_quat=robot.eef_quat
    target_quat=T.rotate_quat(current_quat, np.array([0,0,1])*(-np.pi/2))

    robot.move_to_pose_request(
        target_pos=robot.eef_pos, 
        target_quat= target_quat,
        linear_speed=0.05,
        rotation_speed=0.5,
        max_duration=10,
    )

    # find distance between highest point and lowest corner
    h = lowest_h_seen/1000      #convert to m from mm
   
    held_pos = robot.eef_pos
    lowest_point_pos_mm = lowest_corner_positions_list[lowest_h_rot_index]
    lowest_point_pos = [lowest_point_pos_mm[0]/1000, lowest_point_pos_mm[1]/1000, lowest_point_pos_mm[2]/1000]  #temporary placeholder, EDIT.
    #distance between the two points
    r = np.sqrt((held_pos[0]-lowest_point_pos[0])**2 + (held_pos[1]-lowest_point_pos[1])**2 + (held_pos[2]-lowest_point_pos[2])**2) 
    y_diff = held_pos[1] - lowest_point_pos[1]

    #move towards the centre of the table in x and y direction
    to_move = 0.000161307 - (abs(held_pos[1]-lowest_point_pos[1])/2)
    
    robot.move_fixed_distance_request(
        direction=[0,0,0,0,1,0],
        speed = 0.05,
        target_distance=to_move,
    )
    
    to_move = 0.606725 - (abs(held_pos[0]-lowest_point_pos[0])/2)
    robot.move_fixed_distance_request(
        direction=[0,0,0,1,0,0],
        speed = 0.05,
        target_distance=to_move
    )
    print("Moved fixed distance in x and y.")

    time.sleep(0.2)
 
    #finding line through them
    l = lowest_point_pos[0] - held_pos[0]
    m = lowest_point_pos[1] - held_pos[1]
    n = lowest_point_pos[2] - held_pos[2]

    #find how much to rotate
    to_rotate = np.arccos(m/np.sqrt(l**2 + m**2 + n**2))  #in radians, between 0 and pi
    target_quat=T.rotate_quat(robot.eef_quat, np.array([0,0,1])*(to_rotate))

    robot.move_to_pose_request(
            target_pos=robot.eef_pos, 
            target_quat= target_quat,
            linear_speed=0.05,
            rotation_speed=0.5,
            max_duration=10,
    )
    print("Aligned to the horizontal line")

    time.sleep(0.2)

    #move down so that lowest point touches the table
    robot.move_fixed_distance_request(
        direction=[0,0,0,0,0,-1],
        speed = 0.05,
        target_distance = h
    )

    print("Moved down, Lowest point should touch table")

    time.sleep(0.2)

    #move sideways down so that entire cloth is now on table
    target_pos = []
    target_pos.append(0.606725)
    target_pos.append(r + y_diff)
    target_pos.append(0.247166)

    print("all done")
    v.closeCam()



    #open gripper
    # try:
    #     #rospy.init_node('grasp_client')
    #     result = robot.grasp(width=0.2)  #close: 0.058, open: 0.2
    #     if result:
    #         rospy.loginfo("Goal execution Done!")

    # except rospy.ROSInterruptException:
    #     rospy.loginfo("testing finished")


    #return to starting position
    # robot.move_to_pose_request(
    #     target_pos=[0.306725, 0.000161307, 0.463166],
    #     target_quat=[0, 1, 0, 0.0],
    #     linear_speed=0.05,
    #     rotation_speed=0.5,
    # )

if __name__=="__main__":
    main()
