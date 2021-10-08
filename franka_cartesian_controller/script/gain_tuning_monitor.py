#!/usr/bin/env python
import rospy
import numpy as np
from rich import print
from franka_cartesian_controller.msg import (
    OSCControllerState,
    EndEffectorState,
    MotionPrimitiveInfo,
)
from collections import deque
from threading import Lock


class GainTuningMonitor:
    def __init__(self) -> None:
        rospy.init_node("gain_tuning_monitor")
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
        self._tracking_pos_error = deque([], maxlen=2500)  # 5s
        self._pos_error = deque([], maxlen=5)
        self._ori_error = deque([], maxlen=5)
        self._get_error = 5
        self._lock = Lock()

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
        with self._lock:
            self._tracking_pos_error.append(
                np.array(msg.position_control_error)
            )

    def _mp_info_callback(self, msg):
        self._motion_status = msg.status

    def calc_error(self):
        if self._controller_state["error"] is not None:
            error = np.zeros(6)
            error[:3] = np.array(self._controller_state["error"])[:3] * 1000
            error[3:] = (
                np.array(self._controller_state["error"])[3:] * 180 / np.pi
            )

            if self.motion_type == "linear":
                if self._motion_status == MotionPrimitiveInfo.STATUS_EXECUTING:
                    self._get_error = 5
                if (
                    self._motion_status != MotionPrimitiveInfo.STATUS_EXECUTING
                    and self._get_error > 0
                ):
                    self._pos_error.append(error)
                    self._get_error -= 1
            else:
                self._pos_error.append(error)

    def start_loop(self):
        i = 0
        while True:
            if self.motion_type == "linear":
                self.calc_error()
                if len(self._pos_error) > 1 and i % 500 == 0:
                    print(
                        f"Average position error {np.average(self._pos_error,axis=0)}"
                    )
                    print(
                        f"Position error variance {np.var(self._pos_error, axis=0)}"
                    )
                    print(f"Current position error {self._pos_error[-1]}\n")
                i += 1
                rospy.sleep(1e-3)
            else:
                tracking_pos_error = np.array(self._tracking_pos_error)
                pos_error = [np.abs(i[:3]) * 1000 for i in tracking_pos_error]
                ori_error = [
                    np.abs(i[3:]) * 180 / np.pi for i in tracking_pos_error
                ]
                print(f"average position error (mm) {np.average(pos_error, 0)}")
                print(f"variance of position error {np.std(pos_error, 0)}")
                print(
                    f"average orientation error (deg) {np.average(ori_error, 0)}"
                )
                print(f"variance of orientation error {np.std(ori_error, 0)}\n")
                rospy.sleep(5)

            if rospy.is_shutdown():
                break


if __name__ == "__main__":
    gain_tuning = GainTuningMonitor()
    gain_tuning.start_loop()
