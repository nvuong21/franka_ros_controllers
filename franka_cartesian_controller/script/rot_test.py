import numpy as np
import rospy
import time
from franka_cartesian_controller import motion_generator
from franka_cartesian_controller import transform_util as T

def main():
    robot = motion_generator.MotionGenerator(verbose="debug")
    
    current_quat=robot.eef_quat
    target_quat=T.rotate_quat(current_quat, np.array([0,0,1])*(-np.pi/2))

    robot.move_to_pose_request(
        target_pos=robot.eef_pos, 
        target_quat= target_quat,
        linear_speed=0.05,
        rotation_speed=0.5,
        max_duration=10,
        )

if __name__=="__main__":
    main()