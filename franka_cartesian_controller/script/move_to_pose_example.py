
#!/usr/bin/env python
import numpy as np
#import sys
#sys.path.append()
import time
from franka_cartesian_controller import motion_generator
from franka_cartesian_controller import common
from franka_cartesian_controller import transform_util as T
from pyquaternion import Quaternion

robot = motion_generator.MotionGenerator(verbose="debug")

print("end-effector position before {}".format(robot.eef_pos))
print("end-effector orientation before {}".format(robot.eef_quat))

# # move to desired orientation that is 0.1rad about the x axis
# axis = np.array([1, 0, 0])
# angle = 0.1
# desired_quat = T.rotate_quat(robot.eef_quat, axis * angle)

# robot.move_to_pose_request(
#     target_pos=robot.eef_pos + 0.45,
#     target_quat=desired_quat,
#     linear_speed=0.5,
#     rotation_speed=2,
# )

#start position
# robot.move_to_pose_request(
#     target_pos=[0.306725, 0.000161307, 0.463166],
#     target_quat=[0, 1, 0, 0.0],
#     linear_speed=0.05,
#     rotation_speed=0.5,
#     max_duration=6,
# )

#experiment
# my_quaternion = Quaternion(axis=[0, 0, 1], angle=3.14159265)
# print(my_quaternion)
# elements = my_quaternion.elements
# quat_list = []
# quat_list.append(elements[1])
# quat_list.append(elements[2])
# quat_list.append(elements[3])
# quat_list.append(elements[0])

# current_quat=robot.eef_quat
# target_quat=T.rotate_quat(current_quat, np.array([0,1,0])*(-np.pi/8))

#Start Position 2 in Calibration
#standard
#robot.move_to_pose_request(
#    target_pos=[0.406725, 0.100161307, 0.563166], #xp1:[0.406725, 0.100161307, 0.563166], xp2: 0.336725, 0.000161307, 0.563166
#    target_quat= [0, 1, 0, 0.0],  #xp2: [0.378, 0.926, 0, 0.0], xp3: [0,0.707,0.707,0.0] #xp3: 0, 0.577,0.8167,0.0
#    linear_speed=0.05,
#    rotation_speed=0.5,
#    max_duration=10,
#    )

#Experiment: Move Fixed Distance
# to_move = 0.02
# robot.move_fixed_distance_request(
#         direction=[0,0,0,0,1,0],
#         speed = 0.05,
#         target_distance=to_move,
#     )

#Expirement: Finding centre of given table
# robot.move_to_pose_request(
#     target_pos=[0.606725, 0.000161307, 0.247166], #y: 0.070161307
#     target_quat= [0, 1, 0, 0.0],  #xp2: [0.378, 0.926, 0, 0.0], xp3: [0,0.707,0.707,0.0] #xp3: 0, 0.577,0.8167,0.0
#     linear_speed=0.05,
#     rotation_speed=0.5,
#     max_duration=10,
#     )

#Experiment: Table Touch
# robot.move_to_pose_request(
#     target_pos=[0.506725, 0, 0.247166], #0.000161307
#     target_quat=[0, 1, 0, 0.0],
#     linear_speed=0.05,
#     rotation_speed=0.5,
#     max_duration=10,
# )

# Experiment:
#rotate around to remove the folds upon themselves
def remove_entanglement():
	orig_pos = [0.406725, 0.100161307, 0.563166]
	next_pos = orig_pos
	next_pos[1] = next_pos[1] - 0.1
	next_pos[2] = next_pos[2] + 0.1

	orig_quat = [0,1,0,0.0]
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
	    target_pos = [0.406725, 0.100161307, 0.563166],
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
	    target_pos =[0.406725, 0.100161307, 0.563166],
	    target_quat = orig_quat,
	    linear_speed=0.1,
	    rotation_speed=0.5,
	    max_duration = 15
	)


#Experiment: moving along table
# robot.move_to_contact_request(
#     direction=[0, 1, 0, 0, 0, 0],
#     speed=0.005, #0.005
#     max_duration=5, #5
#     force_thresh=5,
#     target_force=[0,0,-10,0,0,0]
# )

#Experiment: Understanding rotations
# axis = np.array([0, 0, 1])
# angle = np.pi/4
# desired_quat = T.rotate_quat(robot.eef_quat, axis * angle)

# current_quat=robot.eef_quat
# desired_quat=T.rotate_quat(current_quat, np.array([1,0,0])*(np.pi/2))

# robot.move_to_pose_request(
#     target_pos=robot.eef_pos, 
#     target_quat= desired_quat,
#     linear_speed=0.05,
#     rotation_speed=0.5,
#     max_duration=10,
#     )
while True:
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
	print("end-effector position after {}".format(robot.eef_pos))
	print("end-effector orientation after {}".format(robot.eef_quat))
	breakCond = int(input("type 1 to set another position, or anything else to terminate: "))
	if (breakCond!=1):
		break
print("end-effector position after {}".format(robot.eef_pos))
print("end-effector orientation after {}".format(robot.eef_quat))
