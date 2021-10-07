#!/usr/bin/env python
import rospy
import numpy as np
from franka_cartesian_controller.msg import (
    OSCControllerState,
    EndEffectorState,
    MotionPrimitiveInfo,
)


class GainTuningMonitor:
    def __init__(self) -> None:
        self.motion_type = rospy.get_param("/gain_tuner/motion")
        print(self.motion_type)
        # controller state subscriber
        self._controller_state = dict(
            t=None,
            current=EndEffectorState(),
            desired=EndEffectorState(),
            error=None,
        )

        controller_state_topic = "/gain_tuner/controller_state"
        rospy.logdebug(
            f"Try to initialize subscriber to {controller_state_topic}"
        )
        self._controller_state_subscriber = rospy.Subscriber(
            controller_state_topic,
            OSCControllerState,
            self._controller_state_callback,
            queue_size=1,
        )

        #
        self._motion_status = None
        self._mp_info_subscriber = rospy.Subscriber(
            "/gain_tuner/mp_status",
            MotionPrimitiveInfo,
            self._mp_info_callback,
            queue_size=1,
        )

        # average and variance of error
        self._pos_error = []
        self._ori_error = []
        self._get_error = 5

    def _controller_state_callback(self, msg):
        self._controller_state["t"] = msg.header.stamp.to_sec()
        self._controller_state["current"].position = msg.current.position
        self._controller_state["current"].quaternion = msg.current.quaternion
        self._controller_state["current"].velocity = msg.current.velocity
        self._controller_state["current"].force = msg.current.force
        self._controller_state["desired"].position = msg.desired.position
        self._controller_state["desired"].quaternion = msg.desired.quaternion
        self._controller_state["desired"].velocity = msg.desired.velocity
        self._controller_state["desired"].force = msg.desired.force
        self._controller_state["error"] = msg.position_control_error

    def _mp_info_callback(self, msg):
        self._motion_status = msg.status

    def calc_error(self):
        if self.motion_type == "linear":
            if self._motion_status == MotionPrimitiveInfo.STATUS_EXECUTING:
                self._get_error = 5
            if (
                self._motion_status != MotionPrimitiveInfo.STATUS_EXECUTING
                and self._get_error > 0
            ):
                self._pos_error.append(self._controller_state["error"])
                self._get_error -= 1
        else:
            self._pos_error.append(self._controller_state["error"])

    def start_loop(self):
        i = 0
        while True:
            self.calc_error()
            if len(self._pos_error) > 0 and i % 1000 == 0:
                print(
                    f"Average position error {np.average(self._pos_error,axis=0)}"
                )
                print(
                    f"Position error variance {np.var(self._pos_error, axis=0)}"
                )
            i += 1
