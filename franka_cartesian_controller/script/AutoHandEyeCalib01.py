#fully automatic hand eye calibration
#calibrate franka emika with ensenso n35; Fixed external camera
#this file only handles camera ops. Arm movement  handled case by case

########################################delete this line#######################
#ensenso cam srnos: 160718,150534
########################################delete this line#######################

#weight of calibration plate 167.66 g

#ensenso libraries
#from asyncio.windows_events import NULL
from logging import raiseExceptions
from math import degrees
from traceback import print_exception
from ensenso_nxlib import NxLibCommand, NxLibException, NxLibItem
from ensenso_nxlib.constants import *
import ensenso_nxlib.api as api
import os
import time

#other libraries
import argparse
from importlib_metadata import NullFinder
import numpy as np
from torch import double, float32
from franka_cartesian_controller import motion_generator
from franka_cartesian_controller import transform_util as T
from pyquaternion import Quaternion

#from OpenGL import GLU

START_POS_1=[0.306725, 0.000161307, 0.463166]
START_QUAT=[0, 1, 0, 0.0]
START_POS_2=[0.406725, 0.100161307, 0.563166]

#remove manual offset calculation and feed this to api
offset_JsonAsDict = {
                "Rotation": {
                    "Angle": 0, #np.pi/2,
                    "Axis": [1,0,0]
            },
                "Translation": [0,0,63]
            }

calibrate_list = [0,
                    np.array([0,0,1])*(np.pi/8), 
                    np.array([0,1,0])*(np.pi/8), 
                    np.array([1,0,0])*(np.pi/8),
                    0,
                    np.array([0,0,1])*(-np.pi/8),
                    np.array([0,1,0])*(-np.pi/8),
                    np.array([1,0,0])*(-np.pi/8),
                    0,
                    np.array([1,0,0])*(np.pi/8),
                    0,
                    np.array([0,1,0])*(np.pi/8),
                    0,
                    np.array([1,0,0])*(-np.pi/8),
                    0,
                    np.array([0,1,0])*(-np.pi/8),
                    1, 
                    np.array([0,0,1])*(np.pi/8), 
                    np.array([0,1,0])*(np.pi/8), 
                    np.array([1,0,0])*(np.pi/8),
                    1,
                    np.array([0,0,1])*(-np.pi/8),
                    np.array([0,1,0])*(-np.pi/8),
                    np.array([1,0,0])*(-np.pi/8),
                    1,
                    np.array([1,0,0])*(np.pi/8),
                    1,
                    np.array([0,1,0])*(np.pi/8),
                    1,
                    np.array([1,0,0])*(-np.pi/8),
                    1,
                    np.array([0,1,0])*(-np.pi/8),
                    ]


def get_camera_node(serial):
    root = NxLibItem()  # References the root
    cameras = root[ITM_CAMERAS][ITM_BY_SERIAL_NO]  # References the cameras subnode
    for i in range(cameras.count()):
        found = cameras[i].name() == serial
        if found:
            return cameras[i]
        else:
            raise Exception ("no camera serial found")

def main(args):
    robot = motion_generator.MotionGenerator(verbose="debug")

    current_pos = START_POS_1
    current_quat = START_QUAT
    rotation_quat = Quaternion(axis=[1,0,0],degrees=90) #check if rotation is 90 or 270

    transformationDicts = [] ##use this
    parser = argparse.ArgumentParser()
    parser.add_argument("-s", "--serial", type=str, required=True,
                        help="The serial of the stereo camera, you want to open")
    args = parser.parse_args(args)
    
    camera_serial = args.serial

    #initialize nxlib api
    api.initialize()

    #open camera
    openCameraCmd = NxLibCommand(CMD_OPEN)
    openCameraCmd.parameters()[ITM_CAMERAS] = camera_serial
    openCameraCmd.execute()

    #set calib pattern gridspacing
    NxLibItem()[ITM_PARAMETERS][ITM_PATTERN][ITM_GRID_SPACING] = 16

    #discard patterns that already exist in pattern buffer
    discardPatternCmd = NxLibCommand(CMD_DISCARD_PATTERNS)
    discardPatternCmd.execute()

    #turn off projector?
    NxLibItem()[ITM_CAMERAS][ITM_BY_SERIAL_NO][camera_serial][ITM_PARAMETERS][ITM_CAPTURE][ITM_PROJECTOR] = False
    NxLibItem()[ITM_CAMERAS][ITM_BY_SERIAL_NO][camera_serial][ITM_PARAMETERS][ITM_CAPTURE][ITM_FRONT_LIGHT] = False

    #ensure arm is in position
    print("move arm into starting position")
    initInput = 1#int(input("Enter 1 if moved into position, 0 to end: "))
    if initInput==0:
        print("exiting")
        closeCameraCmd = NxLibCommand(CMD_CLOSE)
        closeCameraCmd.execute()
        print("cam closed")
        raise SystemExit
    elif initInput==1:
        print("Calibration captures starting")
        for i in range(len(calibrate_list)):
            ##full block for capture and buffer store
            print("Capture number {} starting".format(i+1))
            #move arm to position

            '''
            #generate random arm pose
            randQuat = Quaternion(axis=[1,0,0],degrees=170)
            targetPositionInMeter=[0.406725, 0.000161307, 0.463166]#randomize
            targetQuaternion = randQuat#[0.0, 0, 1, 0]#randomize(w,x,y,z)
            quatToStore = Quaternion(targetQuaternion)

            targetPositionInMilliMeter = []
            for i in targetPositionInMeter:
                targetPositionInMilliMeter.append(i*1000)

            #get angle axis representation of generated quaternion
            quatAngle = quatToStore.radians
            quatAxis = quatToStore.axis.tolist()

            print("end-effector position before {}".format(robot.eef_quat))
            ##Code to move arm to position
            robot.move_to_pose_request(
            target_pos=targetPositionInMeter,
            target_quat=targetQuaternion,
            linear_speed=0.05,
            rotation_speed=0.5,
            )
            '''
        
            if type(calibrate_list[i]) == int:
                before_quat = current_quat
                if calibrate_list[i] == 0:
                    desired_pos = START_POS_1
                    desired_quat = START_QUAT
                    current_quat = START_QUAT
                elif calibrate_list[i] == 1:
                    current_pos = START_POS_2
                    desired_pos = START_POS_2
                    desired_quat = START_QUAT
                    current_quat = START_QUAT
            else:
                desired_pos = current_pos 
                before_quat = current_quat
                desired_quat = T.rotate_quat(current_quat, calibrate_list[i])
                current_quat = desired_quat
            
            robot.move_to_pose_request(
            target_pos= desired_pos,
            target_quat= desired_quat,
            linear_speed=0.05,
            rotation_speed=0.5,
            max_duration=10,
            )
            
            print("end-effector quaternion after: {}".format(robot.eef_quat))
            print("end effector position after {}".format(robot.eef_pos))

            #Handling cases where robot arm fails to move to new position/orientation
            #change code to ros ecosystem, and directly publish topic, instead of using command line 
            if(before_quat[0]==robot.eef_quat[0] and before_quat[1]==robot.eef_quat[1] and before_quat[2]==robot.eef_quat[2] and before_quat[3]==robot.eef_quat[3]):
                print("arm position not changing, so executing error catcher")
                os.system('rostopic pub /franka_control/error_recovery/goal franka_msgs/ErrorRecoveryActionGoal {}')
                time.sleep(0.1)
                os.system('^C')
                i-=1
                continue

            current_pos_millimeter = []
            for index01 in current_pos:
                current_pos_millimeter.append(index01*1000)

            print("current pos in mm without offset {}".format(current_pos_millimeter))

            #need to subtract 63 mm offset in z direction of end effector frame
            #so, get the inverse of current quart, multiply by 63mm and add to position
            [x,y,z, w] = current_quat

            #Calculating Offset 
            
            unit_current_quat = Quaternion([w,x,y,z]).unit
            inverse_unit_current_quat = unit_current_quat.inverse
            offset = inverse_unit_current_quat.rotate([0,0,63])   #in millimeter
            current_pos_millimeter[0] += offset[0]
            current_pos_millimeter[1] += offset[1]
            current_pos_millimeter[2] += offset[2]
            print("current pos in mm with offset {}".format(current_pos_millimeter))
            #new stuff ends here
            
            #time.sleep(1500)

            quatToStore = Quaternion([w,x,y,z]).rotate(rotation_quat)
            quatAngle = quatToStore.radians
            quatAxis = quatToStore.axis.tolist()


            transformation_angleAxis_JSONasDict = {
                "Rotation": {
                    "Angle": quatAngle,
                    "Axis": quatAxis
            },
                "Translation": current_pos_millimeter
            }

         

            print("ENSURE ROBOT ARM IS IN POSITION FOR CAPTURE\nEnter 1 when arm is in position")
            armPositionCheck = 1#int(input())
            if armPositionCheck==1:
                #capture pattern
                camCaptureCmd = NxLibCommand(CMD_CAPTURE)
                camCaptureCmd.parameters()[ITM_CAMERAS] = camera_serial
                camCaptureCmd.parameters()[ITM_TIMEOUT] = 10000
                camCaptureCmd.execute()

                print("captured; checking if pattern can be recognized")
                patternFound = False
                try:
                    collectPatternCmd = NxLibCommand(CMD_COLLECT_PATTERN)
                    collectPatternCmd.parameters()[ITM_CAMERAS] = camera_serial
                    collectPatternCmd.execute()
                    patternFound = collectPatternCmd.result()[ITM_STEREO].exists()
                except NxLibException:
                    print_exception
                finally:
                    if patternFound:
                        print("Store arm position! Pattern capture for iteration {} succesful!!".format(i+1))
                        transformationDicts.append(transformation_angleAxis_JSONasDict)    
                    else:
                        #i -= 1
                        #transformationDicts.pop(-1)
                        print("pattern not found. Trying again")
                print("Enter 1 to continue, 0 to abort program")
                moveOnCheck = 1#int(input())
                if moveOnCheck==1:
                    pass
                else:
                    break
                
    print("Processing captures")

    #start position
    robot.move_to_pose_request(
        target_pos=[0.306725, 0.000161307, 0.463166],
        target_quat=[0, 1, 0, 0.0],
        linear_speed=0.05,
        rotation_speed=0.5,
        max_duration=6,
    )
    print("Return to Start Position")

    calibrateHandEyeCmd = NxLibCommand(CMD_CALIBRATE_HAND_EYE)
    calibrateHandEyeCmd.parameters()[ITM_SETUP] = VAL_FIXED
    calibrateHandEyeCmd.parameters()[ITM_TRANSFORMATIONS].set_json(json.dumps(transformationDicts))
    #calibrateHandEyeCmd.parameters()[ITM_PATTERN_POSE].set_json(json.dumps(offset_JsonAsDict))
    calibrateHandEyeCmd.execute()

    print(json.loads(calibrateHandEyeCmd.result().as_json(1)))

    #store calibration
    print("storing calibration")
    storeCalibCmd = NxLibCommand(CMD_STORE_CALIBRATION)
    storeCalibCmd.parameters()[ITM_CAMERAS]=camera_serial
    storeCalibCmd.parameters()[ITM_LINK]=True
    storeCalibCmd.execute()
    print("done, exiting")

    getPatternBufferCmd = NxLibCommand(CMD_GET_PATTERN_BUFFER)
    getPatternBufferCmd.execute()
    patternBuffer = getPatternBufferCmd.result().as_json(1)

    print("len of patternbuffer is {}".format(len(patternBuffer)))
    print("len of transformationDicts is{}".format(len(transformationDicts)))

    print("closing camera")
    closeCameraCmd = NxLibCommand(CMD_CLOSE)
    closeCameraCmd.execute()


# Still need to write code to store the calibration
if __name__=="__main__":
    time_start = time.time()
    import sys
    main(sys.argv[1:])
    print("main done")
    time_end = time.time()
    print("took %.2f seconds"%(time_end-time_start))
    continue_check = 0
    robot = motion_generator.MotionGenerator(verbose="debug")
    while True:
        continue_check = int(input("enter 0 to set another point to arm, and any other number to abort:\n"))
        if continue_check!=0:
            break
        else:
            x_in_meters = float(input("input x to set in metres: "))
            y_in_meters = float(input("input y to set in metres: "))
            z_in_meters = float(input("input z to set in metres: "))
            robot.move_to_pose_request(
                target_pos=[x_in_meters,y_in_meters,z_in_meters],
                target_quat=[0, 1, 0, 0.0],
                linear_speed=0.05,
                rotation_speed=0.5,
                max_duration=16,
            )
    print("program ending")
