#!/usr/bin/env python
import rospy
from franka_cartesian_controller.franka_control import FrankaControlInterface

if __name__ == "__main__":
    inertia = [0] * 9
    com = [0, 0, 0.111]
    mass = 0.0625
    franka_control = FrankaControlInterface(init_node=True)
    # set load
    franka_control.setLoad(mass, com, inertia)
    print("Set end-effector")