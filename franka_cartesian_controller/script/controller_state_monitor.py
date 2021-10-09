#!/usr/bin/env python

import rospy
import numpy as np
import matplotlib.pyplot as plt
from franka_cartesian_controller.msg import OSCControllerState, EndEffectorState
from franka_cartesian_controller.monitor import Animation
from collections import deque


class ControllerStateMonitor:
    def __init__(self, ns="gain_tuner", plot_window=10, init_node=True):
        if init_node:
            rospy.init_node("monitor", log_level=rospy.DEBUG)

        # attempt to find namespace in parameter server
        if rospy.get_param("controller_name", "none") != "none":
            ns = rospy.get_param("controller_name", "none")

        self.plot_window = plot_window
        deque_size = 500 * plot_window

        self.controller_state = dict(
            t=deque([], deque_size),
            p=deque([], deque_size),
            # q=deque([], deque_size),
            r=deque([], deque_size),  # r is euler angle (ypr) rep of q
            f=deque([], deque_size),
            pd=deque([], deque_size),
            # qd=deque([], deque_size),
            rd=deque([], deque_size),  # r is euler angle (ypr) rep of q
            pose=deque(
                [], deque_size
            ),  # vector composed of position and euler angles
            posed=deque([], deque_size),
            # fd=deque([], deque_size),
            # finternal=deque([], deque_size),
            er=deque([], deque_size),
        )
        # controller state
        controller_state_topic = "/" + ns + "/controller_state"
        rospy.logdebug(
            f"Try to initialize subscriber to {controller_state_topic}"
        )
        self._controller_state_subscriber = rospy.Subscriber(
            controller_state_topic,
            OSCControllerState,
            self._controller_state_callback,
            queue_size=1,
        )
        labels = [
            "position/x",
            "position/y",
            "position/z",
            "orientation/x",
            "orientation/y",
            "orientation/z",
        ]

        self.animation_pose = Animation(
            self.controller_state["t"],
            [self.controller_state["pose"], self.controller_state["posed"]],
            id=1,
            nrows=3,
            ncols=2,
            sharex_col=True,
            ax_titles=labels,
            legend=["current", "desired"],
            lines_format=["b-", "r--"],
        )

        # --------- position control error
        # self.animation_pose_error = Animation(
        #     self.controller_state["t"],
        #     [self.controller_state["er"]],
        #     id=2,
        #     nrows=3,
        #     ncols=2,
        #     sharex_col=True,
        #     ax_titles=labels,
        #     # legend=["current", "desired"],
        #     # lines_format=["b-","r--"]
        # )
        # force
        labels = [
            "force/x",
            "force/y",
            "force/z",
            "torque/x",
            "torque/y",
            "torque/z",
        ]
        self.animation_pose_error = Animation(
            self.controller_state["t"],
            [self.controller_state["f"]],
            id=2,
            nrows=3,
            ncols=2,
            sharex_col=True,
            ax_titles=labels,
            # legend=["current", "desired"],
            # lines_format=["b-","r--"]
        )

    # ---- SUBSCRIBER CALLBACKS ----
    def _controller_state_callback(self, msg):
        self.controller_state["t"].append(msg.uptime)
        self.controller_state["p"].append(msg.current.position)
        # self.controller_state["q"].append(msg.current.quaternion)
        self.controller_state["r"].append(msg.current.euler_angles)
        self.controller_state["pose"].append(
            msg.current.position + msg.current.euler_angles
        )
        self.controller_state["f"].append(msg.current.force)
        self.controller_state["pd"].append(msg.desired.position)
        self.controller_state["rd"].append(msg.desired.euler_angles)
        self.controller_state["posed"].append(
            msg.desired.position + msg.desired.euler_angles
        )
        # self.controller_state["qd"].append(msg.desired.quaternion)
        # self.controller_state["fd"].append(msg.desired.force)
        # self.controller_state["finternal"].append(msg.internal_force_data)
        self.controller_state["er"].append(msg.position_control_error)

    def live_plot(self):
        self.animation_pose.create_animation()
        self.animation_pose_error.create_animation()

        plt.show()


def run_monitor():
    monitor = ControllerStateMonitor()
    monitor.live_plot()
    import matplotlib.pyplot as plt

    plt.close("all")


if __name__ == "__main__":
    run_monitor()
