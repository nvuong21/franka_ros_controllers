from franka_cartesian_controller import motion_generator

robot = motion_generator.MotionGenerator(verbose="debug")

robot.move_to_contact_request(
    direction=[0, 0, 1, 0, 0, 0],
    speed=0.005,
    max_duration=1,
    force_thresh=60,
    kp=[100, 100, 200, 0, 0, 0],
)
