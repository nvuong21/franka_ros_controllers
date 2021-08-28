"""Interface to services provided by franka_control node
"""
from logging import log
from typing import Set
import rospy
from controller_manager_msgs.srv import (
    SwitchController,
    SwitchControllerRequest,
)
from franka_msgs.srv import (
    SetEEFrame,
    SetKFrame,
    SetKFrameRequest,
    SetEEFrameRequest,
    SetLoad,
    SetLoadRequest,
)
from franka_cartesian_controller.utils import create_service


class FrankaControlInterface:
    def __init__(self, init_node=False, verbose="info") -> None:
        if init_node:
            if verbose == "debug":
                log_level = rospy.DEBUG
            elif verbose == "info":
                log_level = rospy.INFO
            rospy.init_node("franka_control_interface", log_level=log_level)

        self._setKframe_service = create_service(
            "/franka_control/set_K_frame", SetKFrame
        )
        self._setEEframe_service = create_service(
            "/franka_control/set_EE_frame", SetEEFrame
        )
        self._set_load_service = create_service(
            "/franka_control/set_load", SetLoad
        )

        # switch/start/stop controller
        self._switch_controller_service = create_service(
            "/controller_manager/switch_controller", SwitchController
        )

    # transformation is a 4x4 matrix
    def set_Kframe(self, transformation):
        # NOTE need to transpose because the libfranka follows column-major format
        req = SetKFrameRequest()
        req.EE_T_K = transformation.flatten(order="F")
        self._setKframe_service(req)

    # transformation is a 4x4 matrix
    def set_EEframe(self, transformation):
        # NOTE need to transpose because the libfranka follows column-major format
        req = SetEEFrameRequest()
        req.F_T_EE = transformation.flatten(order="F")
        self._setEEframe_service(req)

    def setLoad(self, mass, com_pos, inertia):
        req = SetLoadRequest()
        req.F_x_center_load = com_pos
        req.mass = mass
        req.load_inertia = inertia
        self._set_load_service(req)

    def start_controller(self, controller_name):
        req=SwitchControllerRequest()
        req.start_controllers = [controller_name]
        req.stop_controllers = []
        req.strictness = SwitchControllerRequest.BEST_EFFORT
        self._switch_controller_service(req)

    def stop_controller(self, controller_name):
        req=SwitchControllerRequest()
        req.start_controllers = []
        req.stop_controllers = [controller_name]
        req.strictness = SwitchControllerRequest.BEST_EFFORT
        self._switch_controller_service(req)
        
