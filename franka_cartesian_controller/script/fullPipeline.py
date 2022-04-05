#!bin/bash/python3
#full cloth folding pipeline

import visionUtilsV3 as v
import movementUtilsV2 as m

import numpy
import rospy
import time

from franka_cartesian_controller import motion_generator
from franka_cartesian_controller import common
from franka_cartesian_controller import transform_util as T

from traceback import print_exception

from ensenso_nxlib import NxLibCommand, NxLibItem, NxLibException
from ensenso_nxlib.constants import *
import ensenso_nxlib.api as api

import open3d as o3d
import numpy as np
import cv2


def main():
    v.openCamera(v.CAMERA_SERIAL)
    robot = motion_generator.MotionGenerator(verbose="debug")

    #pick up highest point
    m.goToStart(robot)
    highestPointCoordsToUse = v.convertToArmInputs(v.getHighestPoint(v.denoisePCL(v.getCombinedPCL(5,v.CAMERA_SERIAL))))
    preHighestPoint = highestPointCoordsToUse
    preHighestPoint[2]+=0.01
    current_quat=robot.eef_quat
    grasp_quat=T.rotate_quat(current_quat, np.array([0,0,1])*(-np.pi/2)) #aligning z axis with veritcal axis at highest point and horizontal plane as xy plane
    m.goToPoint(robot,preHighestPoint,quat=grasp_quat)
    m.goToPoint(robot,highestPointCoordsToUse,quat=grasp_quat)
    m.closeGripper(robot)
    m.goToPoint(robot,preHighestPoint,quat=grasp_quat)
    #picked up highest point

    #remove_entanglement
    m.remove_entanglement(robot,grasp_quat)

    #going to inspection point
    m.goToPoint(robot,m.INSPECTION_POS)

    #start lowest point inspection
    rot = 0
    lowestCornerPositionsList=[]
    lowestHeightRotationIndex=-1
    while(rot<2):
        lowestH, lowestCoords, currentCaptureNpArray = v.getLowestPointWhileHanging(v.CAMERA_SERIAL)




    v.closeCamera()


if __name__ == '__main__':
    main()
