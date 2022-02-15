#!/usr/bin/env python
"""Set load for pegs (only need to do once every franka power on).
Require to run the franka_control.launch
"""
import rospy
import argparse
from franka_cartesian_controller.motion_generator import MotionGenerator
from franka_cartesian_controller.franka_control import FrankaControlInterface


def set_load(args):
    if args.shape == "round":
        offset = 0.03
        inertia = [0] * 9
        com = [0, 0, 0.111]
        mass = 0.0754
    elif args.shape == "square":
        offset = 0.036
        inertia = [0] * 9
        com = [0, 0, 0.111]
        mass = 0.0625
    elif args.shape == "triangle":
        offset = 0.036
        inertia = [0] * 9
        com = [0, 0, 0.109]
        mass = 0.0523

    motion_gen = MotionGenerator("debug")
    franka_control = FrankaControlInterface(init_node=False)
    # current_ee_flange = motion_gen.F_T_EE.copy()
    # current_ee_flange[2, 3] += offset
    franka_control.stop_controller("motion_generator")
    # set ee
    # franka_control.set_EEframe(current_ee_flange)
    # set load
    franka_control.setLoad(mass, com, inertia)
    franka_control.start_controller("motion_generator")
    rospy.sleep(0.1)
    # print(motion_gen.F_T_EE)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()

    parser.add_argument(
        "-s", "--shape", type=str, default="round", help="shape of object"
    )
    args = parser.parse_args()
    set_load(args)
