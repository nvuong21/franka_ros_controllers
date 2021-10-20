#!/usr/bin/env python
from franka_cartesian_controller import motion_generator

robot = motion_generator.MotionGenerator(verbose="debug")
robot.move_to_pose_request(
    target_pos=[0.306725, 0.000161307, 0.463166],
    target_quat=[0, 1, 0, 0.0],
    linear_speed=0.3,
    rotation_speed=1.5,
)
