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

#figure out:
TASK_FRAME_POS = (0.0, 0.0, 0.0)
TASK_FRAME_QUAT = (1.0, 0, 0, 0)

length_gripper_finger = 0.045                           #in metres, verify again

def main():
    robot = motion_generator.MotionGenerator(verbose="debug")

    print("end-effector position before {}".format(robot.eef_pos))
    #rospy.init_node('franka_gripper_node')

    #go to a starting position
    robot.move_to_pose_request(
        target_pos=[0.306725, 0.000161307, 0.463166],
        target_quat=[0, 1, 0, 0.0],
        linear_speed=0.05,
        rotation_speed=0.5,
        max_duration = 15
    )

    time.sleep(0.2)

    #get data from camera
    v.openCam("150534")
    v.captureImages(serial="150534")
    raw_npArray_depthMap = v.getDepthMap(serial="150534")
    #o3d.io.write_point_cloud("ridges.pcd",v.np_ArrayToO3d_PCloud(raw_npArray_depthMap))
    v.closeCam()
    npArray_depthMap1 = v.pruneWorkspaceInDepthMap(raw_npArray_depthMap,475,1100,-400,400,150,460)
    print(npArray_depthMap1)
    o3d_PCloud_depthMap1 = o3d.geometry.PointCloud()
    o3d_PCloud_depthMap1.points = o3d.utility.Vector3dVector(npArray_depthMap1)
    o3d_PCloud_depthMap, ind = o3d_PCloud_depthMap1.remove_radius_outlier(nb_points = 20, radius = 50)
    v.displayPCloud(o3d_PCloud_depthMap)
    visual_check = int(input("continue?(0 to abort, 1 to proceed\n"))
    if visual_check==0:
        raise SystemExit
    npArray_depthMap = v.o3d_PCloudToNp_array(o3d_PCloud_depthMap)
    minMaxDict = v.getMinMaxCoords(npArray_depthMap)
    print("printing min max dict\n")
    print(minMaxDict)
    planePCD = v.getPlane_and_towelPCloud(o3d_PCloud_depthMap)[0]
    plane_npArray = v.o3d_PCloudToNp_array(planePCD)
    planeMinMaxDict = v.getMinMaxCoords(plane_npArray)
    print("\nprinting planeMinMaxDict\n")
    print(planeMinMaxDict)
    planeZmax = ((planeMinMaxDict['zMaxPoint'][2])/1000)

    highest_point_pos = [minMaxDict['zMaxPoint'][0]/1000,((minMaxDict['zMaxPoint'][1]/1000)),((minMaxDict['zMaxPoint'][2]/1000))] #get from camera
    print(highest_point_pos)
    d = highest_point_pos[2] - planeZmax                                                 #distance between table and highest point 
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
        max_duration = 15
    )

    #close the gripper
    try:
        #rospy.init_node('grasp_client')
        result = G.grasp_client(width=0.058)
        if result:
            rospy.loginfo("Goal execution Done!")

    except rospy.ROSInterruptException:
        rospy.loginfo("testing finished")

    #lift it up
    robot.move_to_contact_request(
        direction=[0, 0, 1, 0, 0, 0],
        speed=0.02, #0.005
        max_duration=20,
        force_thresh=60,
        kp=[100, 100, 200, 0, 0, 0],
    )


    #open gripper


    #return to starting position
    # robot.move_to_pose_request(
    #     target_pos=[0.306725, 0.000161307, 0.463166],
    #     target_quat=[0, 1, 0, 0.0],
    #     linear_speed=0.05,
    #     rotation_speed=0.5,
    # )

if __name__=="__main__":
    main()