from franka_cartesian_controller import motion_generator

robot = motion_generator.MotionGenerator(verbose="debug")

print("end-effector position before {}".format(robot.eef_pos))
robot.move_to_contact_request(
    direction=[0, 0, 1, 0, 0, 0],
    speed=0.005, #0.005
    max_duration=5, #5
    force_thresh=60,
    kp=[100, 100, 200, 0, 0, 0],
)

print("end-effector position afterc {}".format(robot.eef_pos))