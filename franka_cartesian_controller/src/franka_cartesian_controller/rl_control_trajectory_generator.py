from types import prepare_class
import numpy as np
import sys
import rospy
from dataclasses import dataclass
from typing import List, Tuple, Union
from franka_cartesian_controller import common

from franka_cartesian_controller.msg import (
    RobotState,
    RLPolicyCommand
)
from franka_msgs.msg import FrankaState

import threading, queue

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


class RLControlTrajectoryGenerator:
    """Ros interface for RL policy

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
        rospy.init_node("rl_control_trajectory_generator", log_level=log_level)
        

        self._lock = threading.Lock()

        self._robot_state = dict(t=None, 
                                position=None,
                                quaternion=None,
                                euler_angles=None,
                                velocity=None,
                                force=None)


        # robot state subscriber
        robot_state_topic = "/rl_control_trajectory_generator/robot_state"
        rospy.logdebug(
            f"Try to initialize subscriber to {robot_state_topic}"
        )
        self._robot_state_subscriber = rospy.Subscriber(
            robot_state_topic,
            RobotState,
            self._robot_state_callback,
            queue_size=1
        )

        # wait for state publisher to up
        timeout = 5
        start_time = rospy.get_time()
        while self._robot_state["t"] is None:
            if (rospy.get_time() - start_time) > timeout:
                rospy.logerr("Timed out waiting for joint_states topic")
                return
            rospy.sleep(0.01)
            if rospy.is_shutdown():
                return
        rospy.logdebug(f"Subscribed to {robot_state_topic} topic")

        rl_command_topic ='/rl_control_trajectory_generator/policy_command'
        self._rl_policy_publisher = rospy.Publisher(rl_command_topic, RLPolicyCommand, 1)
        self._command_index = 0
        self._publish_rate = 500
        self._command = RLPolicyCommand()


    def reset(self):
        self._command_index = 0 

    def _robot_state_callback(self, msg):
        with self._lock:
            self._robot_state["t"] = msg.header.stamp.to_sec()
            self._robot_state["position"] = msg.position
            self._robot_state["quaternion"] = msg.quaternion
            self._robot_state["euler_angles"] = msg.euler_angles
            self._robot_state["velocity"] = msg.velocity
            self._robot_state["force"] = msg.force


    def get_state(self):
        with self._lock:
            robot_state = self._robot_state
        return robot_state 


    def write_command_msg(self, data):

        self._command.discrete_time = self._command_index
        self._command.pd = data['pd']
        self._command.qd = data['qd']
        self._command.fd = data['fd']
        self._command.vd = data['vd']
        self._command.u_rl = data['u_rl']
        self._command_index +=1 


    def publish_command(self):
        if not rospy.is_shutdown():
            self._rl_policy_publisher.publish(self._command)



