#!/usr/bin/env python
import numpy as np
from franka_cartesian_controller import motion_generator
import franka_cartesian_controller.transform_util as T

robot = motion_generator.MotionGenerator(verbose="debug")

print("end-effector position before {}".format(robot.eef_pos))
# move to desired orientation that is 0.1rad about the x axis
axis = np.array([1, 0, 0])
angle = 0.1
desired_quat = T.rotate_quat(robot.eef_quat, axis * angle)

robot.move_to_pose_request(
    target_pos=robot.eef_pos + 0.1,
    target_quat=desired_quat,
    linear_speed=0.5,
    rotation_speed=2,
)
print("end-effector position before {}".format(robot.eef_pos))
