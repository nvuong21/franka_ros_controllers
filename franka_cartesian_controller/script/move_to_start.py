#!/usr/bin/env python3
from franka_cartesian_controller import motion_generator

robot = motion_generator.MotionGenerator(verbose="debug")

print("end-effector orientation before {}".format(robot.eef_quat))

#start position
robot.move_to_pose_request(
    target_pos=[0.306725, 0.000161307, 0.463166],
    target_quat=[0, 1, 0, 0.0],
    linear_speed=0.05,
    rotation_speed=0.5,
    max_duration=10,
)

# robot.move_to_pose_request(
#     target_pos=[0.306725, 0.000161307, 0.463166],
#     target_quat=[0, 0, 1, 0.0],
#     linear_speed=0.05,
#     rotation_speed=0.5,
#     max_duration=6,
# )

#experiment
# robot.move_to_pose_request(
#     target_pos=[0.306725, 0.000161307, 0.463166], #xp1: 0.336725, 0.000161307, 0.563166
#     target_quat=[0, 0.577,0.8167,0.0],#xp2: [0.378, 0.926, 0, 0.0], xp3: [0,0.707,0.707,0.0] #xp3: 0, 0.577,0.8167,0.0
#     linear_speed=0.05,
#     rotation_speed=0.5,
#     max_duration=6  
# )

print("end-effector orientation after {}".format(robot.eef_quat))
