import math
import numpy as np
import rospy
import time
from rich import print
from os.path import commonpath
from franka_cartesian_controller import common
from franka_cartesian_controller.msg_wrapper import *
from franka_cartesian_controller.motion_generator import MotionGenerator
from franka_cartesian_controller.franka_control import FrankaControlInterface
from franka_cartesian_controller.monitor import MotionGeneratorMonitor

CONTACT_POSITION = np.array([0.538166, 0.00889556, 0.119288])
CONTACT_TASK_FRAME_POSITION = np.array([0.538166, 0.00889556, 0.139288])
CONTACT_TASK_FRAME_QUATERNION = common.IDENTITY_QUATERNION


def quat_multiply(quaternion1, quaternion0):
    w0, x0, y0, z0 = quaternion0
    w1, x1, y1, z1 = quaternion1
    return np.array(
        (
            -x1 * x0 - y1 * y0 - z1 * z0 + w1 * w0,
            x1 * w0 + y1 * z0 - z1 * y0 + w1 * x0,
            -x1 * z0 + y1 * w0 + z1 * x0 + w1 * y0,
            x1 * y0 - y1 * x0 + z1 * w0 + w1 * z0,
        ),
        dtype=np.float32,
    )


def axisangle2quat(vec):
    # Grab angle
    angle = np.linalg.norm(vec)

    # handle zero-rotation case
    if math.isclose(angle, 0.0):
        return np.array([1.0, 0.0, 0.0, 0.0])

    # make sure that axis is a unit vector
    axis = vec / angle

    q = np.zeros(4)
    q[0] = np.cos(angle / 2.0)
    q[1:] = axis * np.sin(angle / 2.0)
    return q


# ----- test message wrapper
def test_common_msg():
    msg = CommonParam()  # correct
    print(msg)


def test_move_to_pose_msg():
    try:
        msg = MoveToPoseParam()
    except TypeError as e:
        print("an exception should be thrown")
        print(f"{e}")

    # test 1
    msg = MoveToPoseParam(common.ZERO_POSITION, common.IDENTITY_QUATERNION)
    print("TEST 1")
    print(msg)

    msg = MoveToPoseParam(
        target_pos=[1, 2, 3],
        target_quat=[2, 3, 4, 5],
        linear_speed=0.5,
        rotation_speed=0.2,
        max_duration=5,
        task_frame_pos=[0.6, 6, 7],
        task_frame_quat=[7, 4, 5, 1],
        kp=[105] * 6,
        damping_ratio=2.0,
    )
    print("TEST 2")
    print(msg)


def test_move_to_contact_msg():
    try:
        msg = MoveToContactParam()
    except TypeError as e:
        print("an exception should be thrown")
        print(f"{e}")

    # test 1
    msg = MoveToContactParam(np.zeros(6), 2, 1)
    print("TEST 1")
    print(msg)

    msg = MoveToContactParam(
        direction=[1, 0, 0, 0, 0, 0],
        speed=0.5,
        force_thresh=0.2,
        max_duration=5,
        target_force=np.array([0, 0, 10, 0, 0, 0]),
        task_frame_pos=[0.6, 6, 7],
        task_frame_quat=[7, 4, 5, 1],
        kp=[105] * 6,
        damping_ratio=2.0,
    )
    print("TEST 2")
    print(msg)


def test_move_fixed_distance_msg():
    try:
        msg = MoveFixedDistanceParam()
    except TypeError as e:
        print("an exception should be thrown")
        print(f"{e}")

    # test 1
    msg = MoveFixedDistanceParam(np.zeros(6), 2, 1)
    print("TEST 1")
    print(msg)

    msg = MoveFixedDistanceParam(
        direction=[1, 0, 0, 0, 0, 0],
        speed=0.5,
        target_distance=5,
        target_force=np.array([0, 0, 10, 0, 0, 0]),
        task_frame_pos=[0.6, 6, 7],
        task_frame_quat=[7, 4, 5, 1],
        kp=[105] * 6,
        damping_ratio=2.0,
    )
    print("TEST 2")
    print(msg)


def test_insert_by_admittance_msg():
    try:
        msg = InsertByAdmittanceParam()
    except TypeError as e:
        print("an exception should be thrown")
        print(f"{e}")

    # test 1
    msg = InsertByAdmittanceParam(np.zeros(6), [0] * 3)
    print("TEST 1")
    print(msg)

    msg = InsertByAdmittanceParam(
        admittance_gain=[1, 0, 0, 0, 0, 0],
        target_pos=[1, 2, 3],
        max_duration=3,
        target_force=np.array([0, 0, 10, 0, 0, 0]),
        task_frame_pos=[0.6, 6, 7],
        task_frame_quat=[7, 4, 5, 1],
        kp=[105] * 6,
        damping_ratio=2.0,
    )
    print("TEST 2")
    print(msg)


# ---- test motion generator
class MotionGeneratorTest:
    def __init__(self) -> None:
        # set loglevel
        # import subprocess

        # self.p = subprocess.Popen(["python","script/test-monitor.py"])
        # time.sleep(0.5)

        try:
            self.motion_gen = MotionGenerator("debug")
            self.franka_control =FrankaControlInterface(False)
        except Exception as e:
            print(e)
            # self.p.terminate()

    def print_state(self):
        print(self.motion_gen.__dict__)
        # print(self.motion_gen.controller_state["current"].__dict__)
        # print(self.motion_gen.controller_state["desired"].__dict__)
        # print(self.motion_gen.eef_state_task["state"].__dict__)

    def move_to_above_contact_pose(self):
        eef_quat = self.motion_gen.eef_quat
        target_pos = np.zeros(3)
        target_pos[2] += 0.02
        success, time = self.motion_gen.move_to_pose_request(
            target_pos,
            eef_quat,
            task_frame_pos=CONTACT_TASK_FRAME_POSITION,
            linear_speed=0.2,
            rotation_speed=1.0,
            max_duration=3,
        )
        print(success, time)
        print(f"position error {self.motion_gen.pos_error}")

    # ---- SET LOAD, EE
    def set_ee(self):
        current_EE = np.array([0.7071,-0.7071,0,0,0.7071,0.7071,0,0,0,0,1,0,0,0,0.121,1]).reshape((4, 4)).T
        self.franka_control.stop_controller("motion_generator")
        self.franka_control.set_EEframe(current_EE)
        self.franka_control.start_controller("motion_generator")
        rospy.sleep(0.1)
        print(self.motion_gen.F_T_EE)

    def set_load(self):
        self.franka_control.stop_controller("motion_generator")
        inertia = [0]*9
        com = [0, 0, 0.111]
        mass = 0.0754
        self.franka_control.setLoad(mass, com, inertia)
        self.franka_control.start_controller("motion_generator")

    # ---- MOVE TO POSE
    def test_move_to_pose_hold(self):
        target_pos = np.array(self.motion_gen.eef_pos)
        target_quat = np.array(self.motion_gen.eef_quat)
        self.motion_gen.move_to_pose_request(target_pos, target_quat)

    def test_move_to_pose(self):
        start_pos = np.array(self.motion_gen.eef_pos)
        start_quat = np.array(self.motion_gen.eef_quat)
        # target_pos = start_pos - 0.001
        target_pos = start_pos.copy()
        # target_pos[0] += 0.1

        # rotate 10 deg
        vec = np.array((np.pi / 6, np.pi / 6, 0))
        quat = axisangle2quat(vec)
        target_quat = quat_multiply(quat, start_quat)
        # target_quat = start_quat.copy()

        # quick termination
        success, time = self.motion_gen.move_to_pose_request(
            target_pos,
            target_quat,
            linear_speed=1.0,
            rotation_speed=0.5,
            max_duration=5,
        )
        print(success, time)
        print(self.motion_gen.pos_error)

        # default
        # success, time = self.motion_gen.move_to_pose_request(
        #     target_pos, target_quat
        # )
        # # print(success, time)

        # fast movement
        success, time = self.motion_gen.move_to_pose_request(
            start_pos,
            start_quat,
            linear_speed=1.0,
            rotation_speed=1,
            max_duration=5,
        )
        print(success, time)
        print(self.motion_gen.pos_error)

    # ---- MOVE TO CONTACT
    def test_move_to_contact(self):
        # direction = [0, 0, 1, 0, 0, 0]
        direction = [1, 0, 0, 0, 0, 0]
        # direction = [0, 0, 0, 0, 1, 0]
        speed = 0.03
        success, time = self.motion_gen.move_to_contact_request(
            direction=direction, speed=speed, force_thresh=10, max_duration=2
        )
        # print(success, time)

        # test direction and speed
        # direction = [0, 0, -1, 0, 0, 0]
        direction = [-1, 0, 0, 0, 0, 0]
        # direction = [0, 0, 0, 0, -1, 0]
        speed = 0.03
        success, time = self.motion_gen.move_to_contact_request(
            direction=direction, speed=speed, force_thresh=10, max_duration=2
        )
        # print(success, time)

    def test_mtc_vary_gain(self):
        kp_large = np.array([1000] * 3 + [1000] * 3)
        kp_small = np.array([500] * 3 + [1000] * 3)
        damping_ratio = 0.5

        for i in range(6):
            direction = [1, 1, 1, 0, 0, 0]
            # direction = [0, 0, 0, 0, 1, 0]
            kp = kp_small + (kp_large - kp_small) * i / 5
            speed = 0.02
            success, time = self.motion_gen.move_to_contact_request(
                direction=direction,
                speed=speed,
                force_thresh=10,
                max_duration=2,
                kp=kp,
                damping_ratio=damping_ratio,
            )
            # print(success, time)

            # test direction and speed
            # direction = [0, 0, -1, 0, 0, 0]
            direction = [-1, -1, -1, 0, 0, 0]
            # direction = [0, 0, 0, 0, -1, 0]
            speed = 0.02
            success, time = self.motion_gen.move_to_contact_request(
                direction=direction,
                speed=speed,
                force_thresh=10,
                max_duration=2,
                kp=kp,
                damping_ratio=damping_ratio,
            )
            rospy.sleep(1)
            print(f"stiffnes: {kp}")
            print(f"position error: {self.motion_gen.pos_error}\n")

    def test_mtc_rotation_vary_gain(self):
        kp_large = np.array([500, 500, 1000] + [1000] * 3)
        kp_small = np.array([500, 500, 1000] + [500] * 3)
        damping_ratio = 0.5

        for i in range(6):
            direction = [0, 0, 0, 0, 0, 1]
            # direction = [0, 0, 0, 0, 1, 0]
            kp = kp_small + (kp_large - kp_small) * i / 5
            speed = 0.15
            success, time = self.motion_gen.move_to_contact_request(
                direction=direction,
                speed=speed,
                force_thresh=10,
                max_duration=2,
                kp=kp,
                damping_ratio=damping_ratio,
            )
            # print(success, time)

            # test direction and speed
            # direction = [0, 0, -1, 0, 0, 0]
            direction = [0, 0, 0, 0, 0, -1]
            # direction = [0, 0, 0, 0, -1, 0]
            speed = 0.15
            success, time = self.motion_gen.move_to_contact_request(
                direction=direction,
                speed=speed,
                force_thresh=10,
                max_duration=2,
                kp=kp,
                damping_ratio=damping_ratio,
            )
            rospy.sleep(1)
            print(f"stiffnes: {kp}")
            print(f"position error: {self.motion_gen.pos_error}\n")

    def test_mtc_switch(self):
        # kp_large = np.array([100] * 3 + [1000] * 3)
        # kp_small = kp_large / 2
        damping_ratio = 0.5

        for i in range(2):
            direction = [1, 0, 0, 0, 0, 0]
            target_force = np.array([0, 0, -4, 0, 0, 0])
            # direction = [0, 0, 0, 0, 1, 0]
            speed = 0.02
            success, time = self.motion_gen.move_to_contact_request(
                direction=direction,
                speed=speed,
                force_thresh=10,
                max_duration=2,
                target_force=target_force,
                # kp=kp_large,
                # damping_ratio=damping_ratio,
            )
            # print(success, time)

            # test direction and speed
            # direction = [0, 0, -1, 0, 0, 0]
            direction = [-1, 0, 0, 0, 0, 0]
            target_force = np.array([0, 0, 3, 0, 0, 0])
            # direction = [0, 0, 0, 0, -1, 0]
            speed = 0.02
            success, time = self.motion_gen.move_to_contact_request(
                direction=direction,
                # target_force=target_force,
                speed=speed,
                force_thresh=10,
                max_duration=2,
                # kp=kp_large,
                # damping_ratio=damping_ratio,
            )
            rospy.sleep(1.0)
            print(self.motion_gen.pos_error)

    def test_mtc_force_control(self):
        self.move_to_above_contact_pose()
        self.motion_gen.set_reference_joint_nullspace()
        self.motion_gen.reset_offset_force_request()

        # move down to contact
        success, time = self.motion_gen.move_to_contact_request(
            direction=np.array([0, 0, -1, 0, 0, 0]),
            speed=0.02,
            force_thresh=10,
            max_duration=3,
            task_frame_pos=CONTACT_TASK_FRAME_POSITION,
        )

        print(success, time)

        # force control
        success, time = self.motion_gen.move_to_contact_request(
            direction=np.array([0, -1, 0, 0, 0, 0]),
            speed=0.01,
            target_force=np.array([0, 0, -3, 0, 0, 0]),
            force_thresh=10,
            max_duration=2,
        )
        print(success, time)

        # reset controller
        self.motion_gen.reset_controller_request()

        # move up
        self.motion_gen.move_fixed_distance_request(
            direction=np.array([0, 0, 1, 0, 0, 0]),
            speed=0.01,
            target_distance=0.02,
        )

    # ---- MOVE FIXED DISTNACE
    def test_move_fixed_distance(self):
        direction = [-1, 0, 0, 0, 0, 0]
        speed = 0.02
        target_distance = 0.01
        success, time = self.motion_gen.move_fixed_distance_request(
            direction=direction, speed=speed, target_distance=target_distance
        )
        print(success, time)

        # test direction and speed
        direction = [1, 0, 0, 0, 0, 0]
        speed = 0.02
        success, time = self.motion_gen.move_fixed_distance_request(
            direction=direction, speed=speed, target_distance=target_distance
        )
        print(success, time)

    def test_move_fixed_distance_ori(self):
        direction = [0, 0, 0, 0, 1, 0]
        speed = 0.2
        target_distance = np.pi / 2
        success, time = self.motion_gen.move_fixed_distance_request(
            direction=direction, speed=speed, target_distance=target_distance
        )
        print(success, time)

        # test direction and speed
        direction = [0, 0, 0, 0, -1, 0]
        speed = 0.2
        success, time = self.motion_gen.move_fixed_distance_request(
            direction=direction, speed=speed, target_distance=target_distance
        )
        print(success, time)

    # ---- INSERT
    def test_insert(self):
        # admittance_gain = [0.01, 0.01, 0.01] + [0.]*3 # good translational
        admittance_gain = [0.0, 0.0, 0.0] + [0.5] * 3  # good rotational
        # target_pos = self.motion_gen.eef_pos
        target_pos = np.zeros(3)
        kp = np.array([500, 500, 600, 200, 200, 100])
        damping_ratio = 0.5
        success, time = self.motion_gen.insert_by_admittance_request(
            admittance_gain,
            target_pos,
            max_duration=120,
            kp=kp,
            damping_ratio=damping_ratio,
        )
        print(success, time)

    # ---- CONTROLLER SERVICES
    def test_reset_controller(self):
        self.motion_gen.reset_controller_request()

    def test_reset_offset_force(self):
        self.motion_gen.reset_offset_force_request()

    def test_set_reference_joint(self):
        self.motion_gen.set_reference_joint_nullspace()


if __name__ == "__main__":

    def run_monitor():
        monitor = MotionGeneratorMonitor()
        monitor.live_plot()
        import matplotlib.pyplot as plt

        plt.close("all")

    # # run the monitor
    import multiprocessing as mp

    # mp.set_start_method("spawn")
    monitor_process = mp.Process(target=run_monitor)
    monitor_process.start()
    # monitor_process.join()

    # test_common_msg()
    # test_move_to_pose_msg()
    # test_move_to_contact_msg()
    # test_move_fixed_distance_msg()
    # test_insert_by_admittance_msg()
    test = MotionGeneratorTest()
    # test.set_ee()
    # test.set_load()
    # test.print_state()
    # test.test_move_to_pose_hold()
    # test.test_move_to_pose()
    # test.test_move_to_contact()
    # test.test_mtc_vary_gain()
    # test.test_mtc_rotation_vary_gain()
    # test.test_mtc_switch()
    # test.test_mtc_force_control()
    # test.test_move_fixed_distance()
    # test.test_move_fixed_distance_ori()
    test.test_insert()
    # test.test_reset_controller()
    # test.test_reset_offset_force()
    # test.test_set_reference_joint()
    input("Enter to exit")
    monitor_process.terminate()
