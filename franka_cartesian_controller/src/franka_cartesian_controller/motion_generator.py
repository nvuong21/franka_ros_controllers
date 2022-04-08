from types import prepare_class
import numpy as np
import sys
import rospy
from dataclasses import dataclass
from typing import List, Tuple, Union
from franka_cartesian_controller import common
from franka_cartesian_controller.utils import create_service
from franka_cartesian_controller.msg_wrapper import (
    InsertByAdmittanceParam,
    MoveFixedDistanceParam,
    MoveToContactParam,
    MoveToPoseParam,
)
from franka_cartesian_controller.msg import (
    MotionPrimitive,
    OSCControllerState,
    EndEffectorStateStamped,
)
from franka_msgs.msg import FrankaState
from franka_cartesian_controller.srv import MotionGeneratorCommand
from std_srvs.srv import Trigger, TriggerRequest

import actionlib
from franka_gripper.msg import GraspAction, GraspGoal


@dataclass
class EndEffectorState:
    position = None  # 3-length vector
    quaternion = None  # 4-length vector
    velocity = None  # 6-length vector
    force = None  # 6-length vector

    def __repr__(self):
        return str(
            dict(
                position=self.position,
                quaternion=self.quaternion,
                velocity=self.velocity,
                force=self.force,
            )
        )


class MotionGenerator:
    """Interface to send command and store published state

    Args
        verbose (str): ["debug", "info", "warn", "error", "fatal"]
            verbosity level based on ROS (http://wiki.ros.org/Verbosity%20Levels)
    """

    # throw an rospy.exceptions.ROSException if the wait time for service exceeds 5s
    def __init__(self, verbose="info") -> None:
        if verbose == "debug":
            log_level = rospy.DEBUG
        elif verbose == "info":
            log_level = rospy.INFO
        rospy.init_node("motion_generator", log_level=log_level)
        self.controller_name = "motion_generator"

        # service to run motion primitive
        self.service_run_motion_primitive = create_service(
            "/motion_generator/run_motion_primitive",
            MotionGeneratorCommand,
            persistent=True,
        )

        # service to reset controller
        self.service_reset_controller = create_service(
            "/motion_generator/reset_controller", Trigger, persistent=False
        )

        # service to reset offset force
        self.service_reset_offset_force = create_service(
            "/motion_generator/reset_offset_force", Trigger, persistent=False
        )

        # service to reset offset force
        self.service_set_reference_joint = create_service(
            "/motion_generator/set_reference_joint", Trigger, persistent=False
        )

        #gripper
        self.gripper_client = actionlib.SimpleActionClient('/franka_gripper/grasp',GraspAction)
        rospy.loginfo('waiting for the action server to start')
        # print('waiting for the action server to start')
        self.gripper_client.wait_for_server()
        rospy.loginfo('i found a server.')

        # controller state
        self._controller_state = dict(
            t=None,
            current=EndEffectorState(),
            desired=EndEffectorState(),
            error=None,
        )
        # end-effector state in task frame
        self._eef_state_task = dict(t=None, state=EndEffectorState())
        # franka state
        self._robot_state = dict(
            t=None,
            F_T_EE=None,
            q=None
        )

        # controller state subscriber
        controller_state_topic = "/motion_generator/controller_state"
        rospy.logdebug(
            f"Try to initialize subscriber to {controller_state_topic}"
        )
        self._controller_state_subscriber = rospy.Subscriber(
            controller_state_topic,
            OSCControllerState,
            self._controller_state_callback,
            queue_size=1,
        )

        # wait for state publisher to up
        timeout = 5
        start_time = rospy.get_time()
        while self._controller_state["t"] is None:
            if (rospy.get_time() - start_time) > timeout:
                rospy.logerr("Timed out waiting for joint_states topic")
                return
            rospy.sleep(0.01)
            if rospy.is_shutdown():
                return
        rospy.logdebug(f"Subscribed to {controller_state_topic} topic")

        # end-effector state in task frame subscriber
        eef_state_task_topic = "/motion_generator/eef_state_task"
        rospy.logdebug(
            f"Try to initialize subscriber to {eef_state_task_topic}"
        )
        self._eef_task_subscriber = rospy.Subscriber(
            eef_state_task_topic,
            EndEffectorStateStamped,
            self._eef_state_task_callback,
            queue_size=1,
        )

        # wait for publisher to up
        timeout = 5
        start_time = rospy.get_time()
        while self._eef_state_task["t"] is None:
            if (rospy.get_time() - start_time) > timeout:
                rospy.logerr("Timed out waiting for joint_states topic")
                return
            rospy.sleep(0.01)
            if rospy.is_shutdown():
                return
        rospy.logdebug(f"Subscribed to {eef_state_task_topic} topic")

        # franka_state subscriber
        franka_state_topic = "franka_state_controller/franka_states"
        rospy.logdebug(
            f"Try to initialize subscriber to {eef_state_task_topic}"
        )
        self._franka_state_subscriber = rospy.Subscriber(
            franka_state_topic,
            FrankaState,
            self._franka_state_callback,
            queue_size=1,
        )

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

    def _eef_state_task_callback(self, msg):
        self._eef_state_task["t"] = msg.header.stamp.to_sec()
        self._eef_state_task["state"].position = msg.state.position
        self._eef_state_task["state"].quaternion = msg.state.quaternion
        self._eef_state_task["state"].velocity = msg.state.velocity
        self._eef_state_task["state"].force = msg.state.force

    def _franka_state_callback(self, msg):
        self._robot_state["t"] = msg.time
        self._robot_state["F_T_EE"] = msg.F_T_EE
        self._robot_state["q"] = msg.q

    def request_motion(self, motion_type: str, params: dict):
        print(params)
        if motion_type == "MoveToPose":
            return self.move_to_pose_request(**params)
        elif motion_type == "MoveToContact":
            return self.move_to_contact_request(**params)
        elif motion_type == "MoveFixedDistance":
            return self.move_fixed_distance_request(**params)
        elif motion_type == "InsertByAdmittance":
            return self.insert_by_admittance_request(**params)
        else:
            sys.exit("Motion type is not supported")

    def grasp(self, width, speed=0.03):

        goal = GraspGoal()
        #goal.width = 0.058 (closing width), 0.2 (opening width) 
        goal.width = width
        goal.speed = speed
        goal.force = 2
        goal.epsilon.inner = 0.005
        goal.epsilon.outer = 0.005

        self.gripper_client.send_goal(goal)

        wait = self.gripper_client.wait_for_result()

        if not wait:
            rospy.logerr("Action server not available!")
            rospy.signal_shutdown("Action server not available!")
        else:
            return self.gripper_client.get_result()


    def move_to_pose_request(
        self,
        target_pos: Union[Tuple, List] = None,
        target_quat: Union[Tuple, List] = None,
        linear_speed: float = common.POSE_LINEAR_SPEED,
        rotation_speed: float = common.POSE_ROTATION_SPEED,
        max_duration: float = common.POSE_MAX_DURATION,
        task_frame_pos: Union[Tuple, List] = common.BASE_POSITION,
        task_frame_quat: Union[Tuple, List] = common.BASE_QUATERNION,
    ) -> Tuple[bool, float]:
        """Send request to move from current position to a target position and/or target orientation

        Args:
            target_pos (Union[Tuple, List], optional): target position defined in a the task frame
            target_quat (Union[Tuple, List], optional): target orientation defined in a the task frame
            linear_speed (float, optional): [description]. Defaults to common.POSE_LINEAR_SPEED.
                maximum translational speed (in m/s)

            rotation_speed (float, optional): [description]. Defaults to common.POSE_ROTATION_SPEED.
                maximum rotational speed (in m/s)

            max_duration (float, optional): [description]. Defaults to common.POSE_MAX_DURATION.
                maximum moving duration

            task_frame_pos (Union[Tuple, List], optional): [description]. Defaults to common.BASE_POSITION.
                position of the task frame (default to base frame)

            task_frame_quat (Union[Tuple, List], optional): [description]. Defaults to common.BASE_QUATERNION.
                orientation of the task frame (default to base frame)

        Returns:
            Tuple[bool, float]: [description]
        """
        rospy.logdebug("Sending MoveToPose motion request")
        # TODO this only true if task_frame_pos and task_frame_quat is set as default
        if target_pos is None:
            target_pos = self.eef_pos.copy()
        if target_quat is None:
            target_quat = self.eef_quat.copy()
        param = MoveToPoseParam(
            target_pos,
            target_quat,
            linear_speed,
            rotation_speed,
            max_duration,
            task_frame_pos,
            task_frame_quat,
        )

        request = MotionPrimitive()
        request.type = MotionPrimitive.MOVE_TO_POSE
        request.params = param
        response = self.service_run_motion_primitive(request)
        rospy.logdebug("Received MoveToPose motion response")
        return response.success, response.exec_time

    def move_to_pose_accurate_request(
        self,
        target_pos: Union[Tuple, List] = None,
        target_quat: Union[Tuple, List] = None,
        linear_speed: float = common.POSE_LINEAR_SPEED,
        rotation_speed: float = common.POSE_ROTATION_SPEED,
        max_duration: float = common.POSE_MAX_DURATION,
        task_frame_pos: Union[Tuple, List] = common.BASE_POSITION,
        task_frame_quat: Union[Tuple, List] = common.BASE_QUATERNION,
    ) -> Tuple[bool, float]:
        """Send request to move from current position to a target position and/or target orientation

        Args:
            target_pos (Union[Tuple, List], optional): target position defined in a the task frame
            target_quat (Union[Tuple, List], optional): target orientation defined in a the task frame
            linear_speed (float, optional): [description]. Defaults to common.POSE_LINEAR_SPEED.
                maximum translational speed (in m/s)

            rotation_speed (float, optional): [description]. Defaults to common.POSE_ROTATION_SPEED.
                maximum rotational speed (in m/s)

            max_duration (float, optional): [description]. Defaults to common.POSE_MAX_DURATION.
                maximum moving duration

            task_frame_pos (Union[Tuple, List], optional): [description]. Defaults to common.BASE_POSITION.
                position of the task frame (default to base frame)

            task_frame_quat (Union[Tuple, List], optional): [description]. Defaults to common.BASE_QUATERNION.
                orientation of the task frame (default to base frame)

        Returns:
            Tuple[bool, float]: [description]
        """
        rospy.logdebug("Sending MoveToPose motion request")
        # TODO this only true if task_frame_pos and task_frame_quat is set as default
        if target_pos is None:
            target_pos = self.eef_pos.copy()
        if target_quat is None:
            target_quat = self.eef_quat.copy()
        param = MoveToPoseParam(
            target_pos,
            target_quat,
            linear_speed,
            rotation_speed,
            max_duration,
            task_frame_pos,
            task_frame_quat,
        )

        request = MotionPrimitive()
        request.type = MotionPrimitive.MOVE_TO_POSE_ACCURATE
        request.params = param
        response = self.service_run_motion_primitive(request)
        rospy.logdebug("Received MoveToPose motion response")
        return response.success, response.exec_tim

    def move_to_contact_request(
        self,
        direction: Union[Tuple, List],
        speed: float,
        force_thresh: float,
        max_duration: float = common.CONTACT_MAX_DURATION,
        task_frame_pos: Union[Tuple, List] = common.BASE_POSITION,
        task_frame_quat: Union[Tuple, List] = common.BASE_QUATERNION,
        target_force: Union[Tuple, List] = common.ZERO_WRENCH,
        kp: Union[Tuple, List] = common.OSC_CONTROLLER_STIFFNESS,
        damping_ratio: float = common.OSC_CONTROLLER_DAMPING_RATIO,
    ) -> Tuple[bool, float]:
        """Send request to move along an axis with constant speed until `max_duration` secs have passed
        or the contact force between robot and environment exceed `force_thresh

        Args:
            direction (Union[Tuple, List]): a 6d vector defining the translation/rotation direction.
                If the first 3 numbers are defined, the motion is translation, otherwise it's a rotation

            speed (float): speed of movement (m/s for translation and rad/s for rotation)

            force_thresh (float): the force threshold to terminate motion

            max_duration (float, optional): [description]. Defaults to common.POSE_MAX_DURATION.
                maximum moving duration

            task_frame_pos (Union[Tuple, List], optional): [description]. Defaults to common.BASE_POSITION.
                position of the task frame (default to base frame)

            task_frame_quat (Union[Tuple, List], optional): [description]. Defaults to common.BASE_QUATERNION.
                orientation of the task frame (default to base frame)

            target_force (Union[Tuple, List], optional): [description]. Defaults to common.ZERO_WRENCH.
                desired force (expressed to base frame)

            kp (Union[Tuple, List], optional): [description]. Defaults to common.OSC_CONTROLLER_STIFFNESS.
                stiffness of the controller

            damping_ratio (float, optional): [description]. Defaults to common.OSC_CONTROLLER_DAMPING_RATIO.
                damping_ratio of the controller

        Returns:
            Tuple[bool, float]: [description]
        """

        rospy.logdebug("Sending MoveToContact motion request")
        param = MoveToContactParam(
            direction,
            speed,
            force_thresh,
            max_duration,
            task_frame_pos,
            task_frame_quat,
            target_force,
            kp,
            damping_ratio,
        )

        request = MotionPrimitive()
        request.type = MotionPrimitive.MOVE_TO_CONTACT
        request.params = param
        response = self.service_run_motion_primitive(request)
        rospy.logdebug("Received MoveToContact motion response")
        return response.success, response.exec_time

    def move_fixed_distance_request(
        self,
        direction: Union[Tuple, List],
        speed: float,
        target_distance: float,
        task_frame_pos: Union[Tuple, List] = common.BASE_POSITION,
        task_frame_quat: Union[Tuple, List] = common.BASE_QUATERNION,
        target_force: Union[Tuple, List] = common.ZERO_WRENCH,
        kp: Union[Tuple, List] = common.OSC_CONTROLLER_STIFFNESS,
        damping_ratio: float = common.OSC_CONTROLLER_DAMPING_RATIO,
    ) -> Tuple[bool, float]:
        """Send request to move along an axis with constant speed for a fixed distance

        Args:
            direction (Union[Tuple, List]): a 6d vector defining the translation/rotation direction.
                If the first 3 numbers are defined, the motion is translation, otherwise it's a rotation

            speed (float): speed of movement (m/s for translation and rad/s for rotation)

            target_distance (float): the taget translational (m)/rotational (rad) distance

            max_duration (float, optional): [description]. Defaults to common.POSE_MAX_DURATION.
                maximum moving duration

            task_frame_pos (Union[Tuple, List], optional): [description]. Defaults to common.BASE_POSITION.
                position of the task frame (default to base frame)

            task_frame_quat (Union[Tuple, List], optional): [description]. Defaults to common.BASE_QUATERNION.
                orientation of the task frame (default to base frame)

            target_force (Union[Tuple, List], optional): [description]. Defaults to common.BASE_QUATERNION.
                desired force (expressed in task frame)

            kp (Union[Tuple, List], optional): [description]. Defaults to common.OSC_CONTROLLER_STIFFNESS.
                stiffness of the controller

            damping_ratio (float, optional): [description]. Defaults to common.OSC_CONTROLLER_DAMPING_RATIO.
                damping ratio of the controller

        Returns:
            Tuple[bool, float]: [description]
        """
        rospy.logdebug("Sending MoveFixedDistance motion request")
        param = MoveFixedDistanceParam(
            direction,
            speed,
            target_distance,
            task_frame_pos,
            task_frame_quat,
            target_force,
            kp,
            damping_ratio,
        )

        request = MotionPrimitive()
        request.type = MotionPrimitive.MOVE_FIXED_DISTANCE
        request.params = param
        response = self.service_run_motion_primitive(request)
        rospy.logdebug("Received MoveFixedDistance motion response")
        return response.success, response.exec_time

    def insert_by_admittance_request(
        self,
        admittance_gain: Union[Tuple, List],
        target_pos: Union[Tuple, List],
        max_duration: float = common.INSERT_MAX_DURATION,
        task_frame_pos: Union[Tuple, List] = common.BASE_POSITION,
        task_frame_quat: Union[Tuple, List] = common.BASE_QUATERNION,
        target_force: Union[Tuple, List] = common.ZERO_WRENCH,
        kp: Union[Tuple, List] = common.OSC_CONTROLLER_STIFFNESS,
        damping_ratio: float = common.OSC_CONTROLLER_DAMPING_RATIO,
    ) -> Tuple[bool, float]:
        """Insert motion (specific to peginhole)

        Args:
            admittance_gain (Union[Tuple, List]): admittance gain relating feedback force and desired velocity
            target_pos (Union[Tuple, List]): target position for terminate motion
            max_duration (float, optional): [description]. Defaults to common.INSERT_MAX_DURATION.
                Maximum executing direction
            task_frame_pos (Union[Tuple, List], optional): [description]. Defaults to common.BASE_POSITION.
                position of the task frame (default to base frame)

            task_frame_quat (Union[Tuple, List], optional): [description]. Defaults to common.BASE_QUATERNION.
                orientation of the task frame (default to base frame)

            target_force (Union[Tuple, List], optional): [description]. Defaults to common.BASE_QUATERNION.
                desired force (expressed in task frame)

            kp (Union[Tuple, List], optional): [description]. Defaults to common.OSC_CONTROLLER_STIFFNESS.
                stiffness of the controller

            damping_ratio (float, optional): [description]. Defaults to common.OSC_CONTROLLER_DAMPING_RATIO.
                damping ratio of the controller

        Returns:
            Tuple[bool, float]: [description]
        """
        rospy.logdebug("Sending InsertByAdmittance motion request")
        param = InsertByAdmittanceParam(
            admittance_gain,
            target_pos,
            max_duration,
            task_frame_pos,
            task_frame_quat,
            target_force,
            kp,
            damping_ratio,
        )

        request = MotionPrimitive()
        request.type = MotionPrimitive.INSERT_BY_ADMITTANCE
        request.params = param
        response = self.service_run_motion_primitive(request)
        rospy.logdebug("Received InsertByAdmittance motion response")
        return response.success, response.exec_time

    def reset_controller_request(self):
        """Reset controller

        Returns:
            [type]: [description]
        """
        req = TriggerRequest()
        self.service_reset_controller(req)
        return True

    def reset_offset_force_request(self):
        """Set the current force reading of the force torque sensor for offseting

        Returns:
            [type]: [description]
        """
        req = TriggerRequest()
        self.service_reset_offset_force(req)
        return True

    def set_reference_joint_nullspace(self):
        req = TriggerRequest()
        self.service_set_reference_joint(req)
        return True

    def hold_current_pose(self):
        """A simple command that keep the end-effector at the current position"""
        self.move_to_pose_request(
            # target_pos=self.eef_pos,
            # target_quat=self.eef_quat,
            linear_speed=0.01,
            rotation_speed=0.1,
        )

    @property
    def controller_state(self):
        return self._controller_state

    @property
    def eef_state_task(self):
        return self._eef_state_task

    @property
    def eef_pos(self):
        return np.array(self._controller_state["current"].position)

    @property
    def eef_quat(self):
        return np.array(self._controller_state["current"].quaternion)

    @property
    def eef_vel(self):
        return np.array(self._controller_state["current"].velocity)

    @property
    def eef_force(self):
        return np.array(self._controller_state["current"].force)

    @property
    def desired_eef_pos(self):
        return np.array(self._controller_state["desired"].position)

    @property
    def desired_eef_quat(self):
        return np.array(self._controller_state["desired"].quaternion)

    @property
    def desired_eef_vel(self):
        return np.array(self._controller_state["desired"].velocity)

    @property
    def desired_eef_force(self):
        return np.array(self._controller_state["desired"].force)

    @property
    def eef_pos_task(self):
        return np.array(self._eef_state_task["state"].position)

    @property
    def eef_quat_task(self):
        return np.array(self._eef_state_task["state"].quaternion)

    @property
    def eef_vel_task(self):
        return np.array(self._eef_state_task["state"].velocity)

    @property
    def eef_force_task(self):
        return np.array(self._eef_state_task["state"].force)

    @property
    def pos_error(self):
        error = np.array(self._controller_state["error"])
        error[:3] *= 1000
        error[3:] *= 180 / np.pi
        return error

    @property
    def F_T_EE(self):
        return np.array(self._robot_state["F_T_EE"]).reshape((4, 4)).T

    @property
    def joint_position(self):
        return np.array(self._robot_state["q"])


# # wait until func returns True
# def wait_for(func, timeout=5, error_msg=None, success_msg=None):
#     start_time = rospy.get_time()
#     while not func():
#         if (rospy.get_time() - start_time) > timeout:
#             if error_msg:
#                 rospy.logerr(error_msg)
#             return
#         rospy.sleep(0.01)
#         if rospy.is_shutdown():
#             return
#     rospy.logdebug(success_msg)
