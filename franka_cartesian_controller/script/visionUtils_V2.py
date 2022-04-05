#import only 
#utilities for 3d vision using ensenso n35, o3d, np
#dependencies: ensenso_nxlib, open3d, numpy

from traceback import print_exception
from ensenso_nxlib import NxLibCommand, NxLibException, NxLibItem
from ensenso_nxlib.constants import *
import ensenso_nxlib.api as api

import open3d as o3d
import time
import pandas as pd
import numpy
import cv2
import newVisionTech as nv


def get_camera_node(serial):
    root = NxLibItem()  # References the root
    cameras = root[ITM_CAMERAS][ITM_BY_SERIAL_NO]  # References the cameras subnode
    for i in range(cameras.count()):
        found = cameras[i].name() == serial
        if found:
            return cameras[i]
        else:
            raise Exception ("no camera serial found")

def openCam(serial)->int:
    """Opens cam with serial numner supplied in argument"""
    try:
        # Waits for the cameras to be initialized
        api.initialize()

        # Opens the camera with the serial stored in camera_serial variable
        open_cmd = NxLibCommand(CMD_OPEN)
        open_cmd.parameters()[ITM_CAMERAS] = serial
        open_cmd.execute()

        #return 0 for success
        return(0)

    except NxLibException as e:
        print("couldn't open camera with serial {}\n".format(serial))
        print_exception
        print("NxLib error code {}\nerror text: {}".format(e.get_error_code,e.get_error_text))
        #return -1 for failure
        return(-1)

def closeCam():
    try:
        print("closing camera")
        NxLibCommand(CMD_CLOSE).execute()
        print("camera closed")
        return 0
    except:
        print("unable to close cam")
        print("NxLib error code {}\nerror text: {}".format(NxLibException.get_error_code,NxLibException.get_error_text))
        return (-1)

def captureImages(
                  serial,
                  showImage:bool=False,
                  saveImage:bool=False, 
                  showDisparity:bool=False,
                  saveDisparity=False,
                  leftImageName:str=None, 
                  rightImageName:str=None, 
                  leftDispName:str=None, 
                  rightDispName:str=None
                  ):
    try:
        camera = get_camera_node(serial)
            
        capture_cmd = NxLibCommand(CMD_CAPTURE)
        capture_cmd.parameters()[ITM_CAMERAS] = serial
        capture_cmd.execute()

        # Rectify the the captures raw images
        rectification = NxLibCommand(CMD_RECTIFY_IMAGES)
        rectification.execute()

		# Compute the disparity map
        disparity_map = NxLibCommand(CMD_COMPUTE_DISPARITY_MAP)
        disparity_map.execute()

        save_image_cmd = NxLibCommand(CMD_SAVE_IMAGE)

        if saveImage:

            if leftImageName != None:
                save_image_cmd.parameters()[ITM_NODE] = camera[ITM_IMAGES][ITM_RAW][ITM_LEFT].path
                save_image_cmd.parameters()[ITM_FILENAME] = "{}.png".format(leftImageName)
                save_image_cmd.execute()

            if rightImageName != None:
                save_image_cmd.parameters()[ITM_NODE] = camera[ITM_IMAGES][ITM_RAW][ITM_RIGHT].path
                save_image_cmd.parameters()[ITM_FILENAME] = "{}.png".format(rightImageName)
                save_image_cmd.execute()

        if saveDisparity:

            if leftDispName!=None:
                save_image_cmd.parameters()[ITM_NODE] = camera[ITM_IMAGES][ITM_RECTIFIED][ITM_LEFT].path
                save_image_cmd.parameters()[ITM_FILENAME] = "{}.png".format(leftDispName)
                save_image_cmd.execute()

            if rightDispName!=None:
                save_image_cmd.parameters()[ITM_NODE] = camera[ITM_IMAGES][ITM_RECTIFIED][ITM_RIGHT].path
                save_image_cmd.parameters()[ITM_FILENAME] = "{}.png".format(rightDispName)
                save_image_cmd.execute()

        if showImage:
            img = NxLibItem()[ITM_IMAGES][ITM_RAW][ITM_LEFT].get_binary_data()
            img = img[:,:,:3]
            cv2.imshow('captured_left',img)
        
        if showDisparity:
            img = NxLibItem()[ITM_IMAGES][ITM_RECTIFIED][ITM_LEFT].get_binary_data()
            img= img[:,:,:3]
            cv2.imshow('disparity_left',img)

        return (0)

    except NxLibException as e:
        print("Something went wrong.")
        print("NxLib error code {}\nerror text: {}".format(e.get_error_code,e.get_error_text))
        exitCheck = int(input("Do you want to abort?(1 to abort, 0 to continue)\n"))
        if exitCheck==1:
            raise SystemExit
        return(-1)

def _ensenso_to_open3d(ensenso_pc):
	point_cloud = o3d.geometry.PointCloud()

	# Reshape from (m x n x 3) to ( (m*n) x 3)
	vector_3d_vector = ensenso_pc.reshape(
		(ensenso_pc.shape[0] * ensenso_pc.shape[1]), ensenso_pc.shape[2])

	# Filter nans: if a row has nan's in it, delete it
	vector_3d_vector = vector_3d_vector[~numpy.isnan(
		vector_3d_vector).any(axis=1)]
	point_cloud.points = o3d.utility.Vector3dVector(vector_3d_vector)
	return point_cloud

def getDepthMap(serial, asO3D_PCloud=False, asNumpy_array = True):
    try:
        # Compute the point map from the disparitu map
        point_map = NxLibCommand(CMD_COMPUTE_POINT_MAP)
        point_map.execute()
        points = NxLibItem()[ITM_CAMERAS][serial][ITM_IMAGES][ITM_POINT_MAP].get_binary_data()
        point_cloud = _ensenso_to_open3d(points)
        if asO3D_PCloud:
            return point_cloud
        elif asNumpy_array:
            return numpy.asarray(point_cloud.points)
    except:
        print_exception

def pruneWorkspaceInDepthMap(npArray_pointCloud,xMin:int,xMax:int,yMin:int,yMax:int,zMin:int,zMax:int):
    prunedPointCloud = []
    for i in npArray_pointCloud:
        if xMin<i[0]<xMax and yMin<=i[1]<=yMax and zMin<=i[2]<=zMax:
            prunedPointCloud.append([i[0],i[1],i[2]])
    prunedPCloud_npArray = numpy.array(prunedPointCloud)
    return prunedPCloud_npArray

def np_ArrayToO3d_PCloud(npArray_pointCloud):
    o3d_PCloud = o3d.geometry.PointCloud()
    o3d_PCloud.points = o3d.utility.Vector3dVector(npArray_pointCloud)
    return o3d_PCloud

def o3d_PCloudToNp_array(o3d_PCloud):
    return numpy.asarray(o3d_PCloud.points)

def displayPCloud(o3d_PCloud):
    o3d.visualization.draw_geometries([o3d_PCloud])

def savePCloud(o3d_PCloud,name:str):
    o3d.io.write_point_cloud("{}.pcd".format(name),o3d_PCloud)

def getMinMaxCoords(npArray_pointCloud):
    """returns a dictionary. access the required point as xMinPoint/yMaxPoint etc"""
    maxes = numpy.amax(npArray_pointCloud,axis=0)
    mins = numpy.amin(npArray_pointCloud,axis=0)
    return_dict = {}
    for i in npArray_pointCloud.tolist():
        if i[0]==mins[0]:
            return_dict['xMinPoint'] = i
        elif i[0]==maxes[0]:
            return_dict['xMaxPoint'] = i
        elif i[1]==mins[1]:
            return_dict['yMinPoint'] = i
        elif i[1]==maxes[1]:
            return_dict['yMaxPoint'] = i
        elif i[2]==mins[2]:
            return_dict['zMinPoint'] = i
        elif i[2]==maxes[2]:
            return_dict['zMaxPoint'] = i
    return return_dict

def getPlane_and_towelPCloud(o3d_PCloud):
    plane_model, inliers = o3d_PCloud.segment_plane(distance_threshold=1.5,ransac_n=3,num_iterations=2000)
    [a,b,c,d] = plane_model
    outlier_cloud = o3d_PCloud.select_by_index(inliers, invert=True)
    inlier_cloud = o3d_PCloud.select_by_index(inliers).paint_uniform_color([0.8,0.8,0.8])
	# outlier_cloud.paint_uniform_color([0.5,0.5,0.5])
	# o3d.visualization.draw_geometries([inlier_cloud, outlier_cloud],
    #                              		zoom=0.8,
    #                              		front=[-0.4999, -0.1659, -0.8499],
    #                              		lookat=[2.1813, 2.0619, 2.0999],
    #                              		up=[0.1204, -0.9852, 0.1215])

    towelPCD_1 = outlier_cloud #.voxel_down_sample(voxel_size=5)
    planePCD = inlier_cloud
    #for i in o3d_PCloudToNp_array(towelPCD_1):
#	if nv.get_perp_distance_from_plane(i.tolist(),plane_model)>0:
#            newTowelList.append(i.tolist())
#        np.np 
    return planePCD, towelPCD_1, plane_model

def get_combined_pcd(num_pcds):
    openCam("150534")
    captureImages(serial="150534")
    raw_npArray_depthMap = getDepthMap(serial="150534")
    npArray_depthMap = pruneWorkspaceInDepthMap(raw_npArray_depthMap,170,770,-230,440,145,350)
    displayPCloud(np_ArrayToO3d_PCloud((npArray_depthMap)))
    netPointsList = []
    for i in range(num_pcds):
        captureImages(serial="150534")
        raw_npArray_depthMap = getDepthMap(serial="150534")
        npArray_depthMap = pruneWorkspaceInDepthMap(raw_npArray_depthMap,170,770,-230,440,145,350)
        #displayPCloud(np_ArrayToO3d_PCloud((npArray_depthMap)))
        for j in  npArray_depthMap:
            netPointsList.append(j.tolist())
        print('got pcl1')
        #time.sleep(5)
    netPointsNp = numpy.array(netPointsList)
    netPointsPCloud = np_ArrayToO3d_PCloud(netPointsNp)
    displayPCloud(netPointsPCloud)

def get_highest_point(o3d_PCloud):
    my_pcd_npArray_unrounded = o3d_PCloudToNp_array(o3d_PCloud)
    my_pcd_npArray=my_pcd_npArray_unrounded.round()
    pruned_npArray = pruneWorkspaceInDepthMap(my_pcd_npArray,170,770,-230,440,145,350)
    pruned_PCloud = np_ArrayToO3d_PCloud(pruned_npArray)
    #displayPCloud(pruned_PCloud)
    planePCD, towel_raw_PCD, plane_eqn_coeffs = getPlane_and_towelPCloud(pruned_PCloud)
    #displayPCloud(planePCD)
    #displayPCloud(towel_raw_PCD)
    raw_towel_npArray = o3d_PCloudToNp_array(towel_raw_PCD)
    new_towel_pts = []
    for i in raw_towel_npArray:
        if (((plane_eqn_coeffs[0]*i[0])+(plane_eqn_coeffs[1]*i[1])+(plane_eqn_coeffs[2]*i[2])+(plane_eqn_coeffs[3]))>0):
            new_towel_pts.append(i.tolist())
    step1_towel_npArray = numpy.asarray(new_towel_pts)
    step1_towel_pcd = np_ArrayToO3d_PCloud(step1_towel_npArray)
    #print("displaying step1")
    #displayPCloud(step1_towel_pcd)
    cl, indx = step1_towel_pcd.remove_statistical_outlier(nb_neighbors=20, std_ratio=0.75)
    step2_towel_pcd = step1_towel_pcd.select_by_index(indx)
    #print("displaying step2")
    #displayPCloud(step2_towel_pcd)
    cl1, indx1 = step2_towel_pcd.remove_radius_outlier(nb_points=200,radius = 50)
    final_towel_pcd = step2_towel_pcd.select_by_index(indx1)
    print("displaying final")
    displayPCloud(final_towel_pcd)
    final_towel_npArray = o3d_PCloudToNp_array(final_towel_pcd)
    heights_list = []
    highest_z = 0
    dist_den = ((plane_eqn_coeffs[0]**2)+(plane_eqn_coeffs[1]**2)+(plane_eqn_coeffs[2]**2))**0.5
    for j in final_towel_npArray:
        height_temp = ((plane_eqn_coeffs[0]*j[0])+(plane_eqn_coeffs[1]*j[1])+(plane_eqn_coeffs[2]*j[2])+(plane_eqn_coeffs[3]))/dist_den
        if height_temp>highest_z:
            highest_z = height_temp
        heights_list.append(height_temp)
    top_twenty_pct_height = []
    highest_xyz = []
    for k in range(len(heights_list)):
        if heights_list[k]>10:
            if heights_list[k]==highest_z:
                highest_xyz = final_towel_npArray[k]
                top_twenty_pct_height.append(final_towel_npArray[k])
            elif heights_list[k]>0.8*highest_z:
                top_twenty_pct_height.append(final_towel_npArray[k])
        top_twenty_pct_height_npArray = numpy.array(top_twenty_pct_height)
    print(top_twenty_pct_height_npArray.shape)
    print(highest_z)
    print(highest_xyz)
    top_twenty_pct_height_pcd = np_ArrayToO3d_PCloud(top_twenty_pct_height_npArray)
    print("display top 20 pct")
    displayPCloud(top_twenty_pct_height_pcd)
    return highest_xyz


if __name__ == "__main__":
    get_combined_pcd(5)
    closeCam()
    print("cam closed")
    exit()
    """
    myPcloud = o3d.io.read_point_cloud("ridges.pcd")
    #displayPCloud(myPcloud)
    my_pcd_npArray_unrounded = o3d_PCloudToNp_array(myPcloud)
    my_pcd_npArray=my_pcd_npArray_unrounded.round()
    pruned_npArray = pruneWorkspaceInDepthMap(my_pcd_npArray,475,1100,-400,400,150,460)
    pruned_PCloud = np_ArrayToO3d_PCloud(pruned_npArray)
    #displayPCloud(pruned_PCloud)
    planePCD, towel_raw_PCD, plane_eqn_coeffs = getPlane_and_towelPCloud(pruned_PCloud)
    #displayPCloud(planePCD)
    #displayPCloud(towel_raw_PCD)
    raw_towel_npArray = o3d_PCloudToNp_array(towel_raw_PCD)
    new_towel_pts = []
    for i in raw_towel_npArray:
        if (((plane_eqn_coeffs[0]*i[0])+(plane_eqn_coeffs[1]*i[1])+(plane_eqn_coeffs[2]*i[2])+(plane_eqn_coeffs[3]))>0):
            new_towel_pts.append(i.tolist())
    step1_towel_npArray = numpy.asarray(new_towel_pts)
    step1_towel_pcd = np_ArrayToO3d_PCloud(step1_towel_npArray)
    #displayPCloud(step1_towel_pcd)
    cl, indx = step1_towel_pcd.remove_statistical_outlier(nb_neighbors=20, std_ratio=0.75)
    step2_towel_pcd = step1_towel_pcd.select_by_index(indx)
    #displayPCloud(step2_towel_pcd)
    cl1, indx1 = step2_towel_pcd.remove_radius_outlier(nb_points=200,radius = 50)
    final_towel_pcd = step2_towel_pcd.select_by_index(indx1)
    displayPCloud(final_towel_pcd)
    final_towel_npArray = o3d_PCloudToNp_array(final_towel_pcd)
    heights_list = []
    highest_z = 0
    for j in final_towel_npArray:
        height_temp = ((plane_eqn_coeffs[0]*j[0])+(plane_eqn_coeffs[1]*j[1])+(plane_eqn_coeffs[2]*j[2])+(plane_eqn_coeffs[3]))
        if height_temp>highest_z:
            highest_z = height_temp
        heights_list.append(height_temp)
    top_twenty_pct_height = []
    highest_xyz = []
    for k in range(len(heights_list)):
        if heights_list[k]==highest_z:
            highest_xyz = final_towel_npArray[k]
            top_twenty_pct_height.append(final_towel_npArray[k])
        elif heights_list[k]>0.8*highest_z:
            top_twenty_pct_height.append(final_towel_npArray[k])
    top_twenty_pct_height_npArray = numpy.array(top_twenty_pct_height)
    print(top_twenty_pct_height_npArray.shape)
    print(highest_z)
    print(highest_xyz)
    top_twenty_pct_height_pcd = np_ArrayToO3d_PCloud(top_twenty_pct_height_npArray)
    displayPCloud(top_twenty_pct_height_pcd)
    """
    #print("DO NOT RUN THIS FILE. IMPORT ONLY.")
    #raise SystemExit
