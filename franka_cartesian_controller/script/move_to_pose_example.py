#!/usr/bin/env python
import numpy as np
#import sys
#sys.path.append()
from franka_cartesian_controller import motion_generator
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

current_quat=robot.eef_quat
target_quat=T.rotate_quat(current_quat, np.array([0,1,0])*(-np.pi/8))

robot.move_to_pose_request(
    target_pos=[0.406725, 0.100161307, 0.563166], #xp1:[0.406725, 0.100161307, 0.563166], xp2: 0.336725, 0.000161307, 0.563166
    target_quat= [0, 1, 0, 0.0],  #xp2: [0.378, 0.926, 0, 0.0], xp3: [0,0.707,0.707,0.0] #xp3: 0, 0.577,0.8167,0.0
    linear_speed=0.05,
    rotation_speed=0.5,
    max_duration=10,
    )


print("end-effector position after {}".format(robot.eef_pos))
print("end-effector orientation after {}".format(robot.eef_quat))
