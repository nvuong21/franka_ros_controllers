from franka_cartesian_controller import motion_generator

robot = motion_generator.MotionGenerator(verbose="debug")

print("end-effector position before {}".format(robot.eef_pos))
robot.move_to_pose_request(
    target_pos=robot.eef_pos + 0.1,
    linear_speed=0.5
)
print("end-effector position before {}".format(robot.eef_pos))
