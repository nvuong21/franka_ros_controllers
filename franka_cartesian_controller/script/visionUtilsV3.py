#!/bin/bash/python3
#utils file for cloth folding project
#contains utils specific to ensenso camera (Ensenso N35) and general utils for cloth indx_for_initial_denoising
#uses ensenso_nxlib, open3d, numpy, cv2
#camera serial for Ensenso N35 is defined here as a constant. Change it to use a different camera.
#All operations in functions in this file use millimeter. Use mm2m function to convert results to metres.

#IMPORT ONLY.DO NOT USE AS MAIN

from traceback import print_exception

from ensenso_nxlib import NxLibCommand, NxLibItem, NxLibException
from ensenso_nxlib.constants import *
import ensenso_nxlib.api as api

import open3d as o3d
import time
import numpy as np
import cv2

#define constants
CAMERA_SERIAL = "150534"
CLAW_OFFSET_MM = 42
CALIBRATION_OFFSETS_MM = [40,-55,37]
WORKSPACE_X_MIN_MM = 170
WORKSPACE_Y_MIN_MM =-230
WORKSPACE_Z_MIN_MM = 145
WORKSPACE_X_MAX_MM = 770
WORKSPACE_Y_MAX_MM = 440
WORKSPACE_Z_MAX_MM = 500

def getCameraNode(serial:str):
    """
    Input is a string containing the serial number of the camera you want to use.
    Returns the node of that camera in NxLib tree.
    You can then use this node to read/write camera data/parameters.
    """
    api.initialize()
    root = NxLibItem()  # References the root
    cameras = root[ITM_CAMERAS][ITM_BY_SERIAL_NO]  # References the cameras subnode
    for i in range(cameras.count()):
        found = cameras[i].name() == serial
        if found:
            return cameras[i]
        else:
            raise Exception ("no camera serial found")


def openCamera(serial:str)->int:
    """
    This must always be the 1st/2nd function used when using the cameras.
    Takes a string containing serial number of the camera that you want to use as input.
    Initializes the nxLib API and opens the camera.
    Returns 0 for success, -1 for error.
    """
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


def closeCamera():
    """
    This must always be the last function while using a camera.
    Closes ALL cameras.
    Returns 0 for success, -1 for error.
    """
    try:
        print("closing camera")
        NxLibCommand(CMD_CLOSE).execute()
        print("camera closed")
        return 0
    except:
        print("unable to close cam")
        print_exception
        print("NxLib error code {}\nerror text: {}".format(NxLibException.get_error_code,NxLibException.get_error_text))
        return (-1)


def captureImages(
                  serial:str,
                  showImage:bool=False,
                  saveImage:bool=False,
                  showDisparity:bool=False,
                  saveDisparity=False,
                  leftImageName:str=None,
                  rightImageName:str=None,
                  leftDispName:str=None,
                  rightDispName:str=None
                  ):
    """
    Captures image(s) and computes disparity map from the camera whose serial is supplied as input.
    All args other than serial are optional.
    //showImage and showDisparity might be broken? check.
    Returns 0 for success, -1 for error.
    """
    try:
        camera = getCameraNode(serial)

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


def convertEnsensoPCLToOpen3dPCL(ensenso_pcl):
    """
    Converts point clouds from Ensenso native format to Open3d point clouds
    Takes a single Ensenso point cloud as input, outputs single open3d point cloud
    """
    point_cloud = o3d.geometry.PointCloud()

    # Reshape from (m x n x 3) to ( (m*n) x 3)
    vector_3d_vector = ensenso_pcl.reshape(
            (ensenso_pcl.shape[0] * ensenso_pcl.shape[1]), ensenso_pcl.shape[2])
    # Filter nans: if a row has nan's in it, delete it
    vector_3d_vector = vector_3d_vector[~np.isnan(
        vector_3d_vector).any(axis=1)]
    point_cloud.points = o3d.utility.Vector3dVector(vector_3d_vector)
    return point_cloud


def getDepthMap(serial, asO3dPCL=False, asNpArray = True):
    """
    Gets depth map from ensenso cam when disparity map has already been computed.
    Returns depth map as Open3d point cloud or np array, as specified in args.
    """
    try:
        # Compute the point map from the disparitu map
        point_map = NxLibCommand(CMD_COMPUTE_POINT_MAP)
        point_map.execute()
        points = NxLibItem()[ITM_CAMERAS][serial][ITM_IMAGES][ITM_POINT_MAP].get_binary_data()
        point_cloud = convertEnsensoPCLToOpen3dPCL(points)
        if asO3dPCL:
            return point_cloud
        elif asNpArray:
            return np.asarray(point_cloud.points)
    except:
        print_exception


def pruneWorkspaceInDepthMap(npArray_pointCloud,
                                xMin:int=WORKSPACE_X_MIN_MM,
                                xMax:int=WORKSPACE_X_MAX_MM,
                                yMin:int=WORKSPACE_Y_MIN_MM,
                                yMax:int=WORKSPACE_Y_MAX_MM,
                                zMin:int=WORKSPACE_Z_MIN_MM,
                                zMax:int=WORKSPACE_Z_MAX_MM
                                ):
    """
    Takes depth map as numpy array as input, and minimum and maximum limits for each axis.
    Prunes depth map according to supplied arguments.
    Returns pruned depth map as numpy array.
    """
    prunedPointCloud = []
    for i in npArray_pointCloud:
        if xMin<i[0]<xMax and yMin<=i[1]<=yMax and zMin<=i[2]<=zMax:
            prunedPointCloud.append([i[0],i[1],i[2]])
    prunedPCloud_npArray = np.array(prunedPointCloud)
    return prunedPCloud_npArray


def npArrayToO3dPCL(npArray_pointCloud):
    """
    Converts input numpy array formatted depth map to open3d point cloud.
    """
    o3d_PCloud = o3d.geometry.PointCloud()
    o3d_PCloud.points = o3d.utility.Vector3dVector(npArray_pointCloud)
    return o3d_PCloud


def o3dPCLToNpArray(o3dPCL):
    """
    Converts input open3d point cloud to numpy (nested) array format.
    """
    return np.asarray(o3dPCL.points)


def displayPCL(o3dPCL):
    """
    Displays input open3d point cloud.
    """
    o3d.visualization.draw_geometries([o3dPCL])


def savePCL(o3dPCL,name:str):
    """
    Saves input point cloud as "<name>.pcd".
    Takes an open3d pointcloud object and a string(name) as input.
    """
    o3d.io.write_point_cloud("{}.pcd".format(name),o3dPCL)


def getMinMaxCoordinates(npArray_pointCloud)->dict:
    """
    Takes a single numpy array formatted depth map as input.
    Outputs a dictionary containing coordinates of points having the minimum and maximum values on each axis
    """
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


def getNormalDistanceToPlane(pointCoords:list,planeCoeffs:list)->float:
    """
    Takes coordinates of a point, and coefficients of the equation of a plane (Ax+By+Cz+D=0) as Input
    Outputs normal distance from point to plane.
    """
    distance = ((pointCoords[0]*planeCoeffs[0])+(pointCoords[1]*planeCoeffs[1])+(pointCoords[2]*planeCoeffs[2])+(planeCoeffs[3]))/(((planeCoeffs[0]**2)+(planeCoeffs[1]**2)+(planeCoeffs[2]**2))**0.5)
    return distance


def getPointToPointDistance(point1:list,point2:list)->float:
    """
    Takes coordinates of two points as input.
    Outputs distance betweeen the points.
    """
    dist = 0
    for i in range(3):
            dist+=abs((point1[i]**2)-(point2[i]**2))
    dist = dist**0.5
    return dist


def getCombinedPCL(num_pcds:int,serial:str):
    """
    Outputs an open3d point cloud which is a combination of a number of point cloud Captures
    num_pcds is number of captures to combine, serial is the camera to use for the captures
    Be sure to denoise the capture after using this function, as this function fills gaps in PCLs,
    But that also means this function combines noise from all the individual PCLs as well
    """
    netPointsList = []
    for i in range(num_pcds):
        captureImages(serial=serial)
        raw_npArray_depthMap = getDepthMap(serial=serial)
        npArray_depthMap = pruneWorkspaceInDepthMap(
                                                    raw_npArray_depthMap,
                                                    WORKSPACE_X_MIN_MM,
                                                    WORKSPACE_X_MAX_MM,
                                                    WORKSPACE_Y_MIN_MM,
                                                    WORKSPACE_Y_MAX_MM,
                                                    WORKSPACE_Z_MIN_MM,
                                                    WORKSPACE_Z_MAX_MM
                                                    )
        for j in  npArray_depthMap:
            netPointsList.append(j.tolist())
        netPointsNp = np.array(netPointsList)
    netPointsPCloud = npArrayToO3dPCL(netPointsNp)
    displayPCL(netPointsPCloud)
    print('combi pcd done')
    return netPointsPCloud


def denoisePCL(pcl,nb_points_=16,nb_neighbors_=20,std_ratio_=0.75,radius_=50,downsample_k=5):
    """
    Takes open3d point cloud as input.
    Denoises first using statistaical outlier removal (avg dist to neighbors)
    Downsamples point cloud between first and seconf denoising
    Denoises second time using radius outlier removal (number of points in given radius)
    """
    noise_index_1, index_for_stat_denoise = pcl.remove_statistical_outlier(nb_neighbors=nb_neighbors_,std_ratio=std_ratio_)
    pcl_stat_denoised = pcl.select_by_index(index_for_stat_denoise)
    downsampled_pcl = pcl_stat_denoised.uniform_down_sample(downsample_k)
    noise_index_2, index_for_rad_denoise = downsampled_pcl.remove_radius_outlier(nb_points=nb_points_,radius=radius_)
    return_pcl = downsampled_pcl.select_by_index(index_for_rad_denoise)
    print("denoised")
    return return_pcl


def getPlaneAndTowelPCL(o3d_PCloud,towelHeightThreshold=3):
    """
    Takes a single open3d point cloud as input.
    Outputs different point clouds for plane and towel.
    Also outputs coefficients of equations of plane (Ax+By+Cz+D=0) as a list
    """
    plane_model, inliers = o3d_PCloud.segment_plane(distance_threshold=1.5,ransac_n=3,num_iterations=2000)
    [a,b,c,d] = plane_model
    outlier_cloud = o3d_PCloud.select_by_index(inliers, invert=True)
    inlier_cloud = o3d_PCloud.select_by_index(inliers).paint_uniform_color([0.8,0.8,0.8])
    towelPCD_1 = outlier_cloud
    #towelPCD_1 = denoisePCL(towelPCD_0,downsample_k=10)
    displayPCL(towelPCD_1)
    planePCD = inlier_cloud
    print(len(towelPCD_1.points))
    newTowelList = []
    for i in range(len(towelPCD_1.points)):
        thisPoint = towelPCD_1.points[i]
        distToPlane = getNormalDistanceToPlane(thisPoint,plane_model)
        #if i%100 ==0:
            #print(i)
        if distToPlane>towelHeightThreshold:
            newTowelList.append(thisPoint)
        towelPCD = npArrayToO3dPCL(np.asarray(newTowelList))
    return planePCD, towelPCD, plane_model


def getHighestPoint(o3d_PCloud):
    """
    Takes an open3d pointcloud as input and return coordinates of the highest point in the PointCloud
    """
    planePCD, towelPCD, plane_eqn_coeffs = getPlaneAndTowelPCL(o3d_PCloud)
    print("plane eqn coeffs are: {}".format(plane_eqn_coeffs))
    towelPCD_denoised = denoisePCL(pcl=towelPCD,downsample_k=5)
    highest_coords = []
    highest_z = -10000
    for i in o3dPCLToNpArray(towelPCD_denoised):
            point_to_plane_dist=getNormalDistanceToPlane(i,plane_eqn_coeffs)
            if point_to_plane_dist>highest_z:
                    highest_z = point_to_plane_dist
                    highest_coords = i.tolist()
    return highest_coords


def getLowestPointWhileHanging(serial):
    """
    Takes camera serial as input, gets depth map from camera, and gets lowest point of a towel that is hanging above a Table
    Threshold value for "hanging" is 20mm above towel.
    Returns height of lowest point above table (even if table is not the XY plane), coordinates of lowest point, and the numpy array formatted depth map of the hanging towel.
    """
    prunedPCL = denoisePCL(pcl=getCombinedPCL(5,serial))
    planePCL, towelPCL, planeEqnCoeffs = getPlaneAndTowelPCL(prunedPCL)
    towelPCL_denoised = denoisePCL(pcl=towelPCL_denoised,downsample_k=3)
    abovePlanePointsList = []
    heightsAbovePlaneList = []
    lowest_z = 100000
    for i in o3dPCLToNpArray(towelPCL_denoised):
        pointToPlaneDist = getNormalDistanceToPlane(i,planeEqnCoeffs)
        if (pointToPlaneDist>20):
            abovePlanePointsList.append(i.tolist())
            heightsAbovePlaneList.append(pointToPlaneDist)
            if pointToPlaneDist<lowest_z:
                lowest_z = pointToPlaneDist
                lowestPointWhileHanging = i.tolist()
    print("lowest point while hanging is {}".format(lowestPointWhileHanging))
    print("lowest height while hanging is {}".format(lowest_z))
    abovePlanePointsNpArray = np.array(abovePlanePointsList)
    displayPCL(npArrayToO3dPCL(abovePlanePointsNpArray))
    return(lowest_z,lowestPointWhileHanging,abovePlanePointsNpArray)


def convertToArmInputs(pointCoords):
    """
    Takes a single point's coordinates (in mm) as input and adds claw & calibration offset and converts to m
    """
    final_pointCoords = []
    pointCoords[2]+=CLAW_OFFSET_MM
    for i in range(3):
        final_pointCoords.append((pointCoords[i]+CALIBRATION_OFFSETS_MM[i])/1000)
    return final_pointCoords

if __name__ == '__main__':
    print("This file is import only. Do not run.")
    raise SystemExit
