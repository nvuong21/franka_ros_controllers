from types import prepare_class
import numpy as np
import sys
import rospy
from dataclasses import dataclass
from typing import List, Tuple, Union
from franka_cartesian_controller import common

from franka_cartesian_controller.msg import (
    RobotState,
    RLPolicyCommand,
    JointAngles,
    TrajectoryData, 
)


import threading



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
        robot_state_topic = "/rl_control_trajectory_generator/trajectory_data"
        rospy.logdebug(
            f"Try to initialize subscriber to {robot_state_topic}"
        )
        self._robot_state_subscriber = rospy.Subscriber(
            robot_state_topic,
            TrajectoryData,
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
        self._rl_policy_publisher = rospy.Publisher(rl_command_topic, RLPolicyCommand, queue_size=1)
 
        initial_pose_topic = '/rl_control_trajectory_generator/initial_pose'
        self._initial_pose_publisher = rospy.Publisher(initial_pose_topic, JointAngles, queue_size=1)

        self._publish_rate = 1000
        self._command = RLPolicyCommand()
        self._initial_pose = JointAngles()



    def _robot_state_callback(self, msg):
        with self._lock:
            self._robot_state["t"] = msg.header.stamp.to_sec()
            self._robot_state["position"] = msg.position
            self._robot_state["quaternion"] = msg.quaternion
            self._robot_state["euler_angles"] = msg.euler_angles
            self._robot_state["velocity"] = msg.velocity
            self._robot_state["force"] = msg.force
            self._robot_state['force_raw']=msg.force_raw
            self._robot_state['q']=msg.q
            self._robot_state['dq']=msg.dq
            self._robot_state['dq_raw']=msg.dq_raw
            self._robot_state['torque_command']=msg.torque_command
            self._robot_state['torque_sensor']=msg.torque_sensor
            self._robot_state['u_force']=msg.u_force
            self._robot_state['a_pos']=msg.a_pos
            self._robot_state['a_rot ']=msg.a_rot




    def get_state(self):
        with self._lock:
            robot_state = self._robot_state

        for key, value in robot_state.items():
            if key != 't':
                value = np.array(list(value))
                robot_state[key] = value 

        return robot_state 


    def write_command_msg(self, data):

        self._command.discrete_time = data['discrete_time']
        self._command.pd = data['pd']
        self._command.qd = data['qd']
        self._command.fd = data['fd']
        self._command.vd = data['vd']
        self._command.u_rl = data['u_rl']
        self._command.Kp_rt = data['Kp']
        self._command.Kd_rt = data['Kd']        
        self._command.Kf_rt = data['Kf']

    def publish_command(self):
        # while not rospy.is_shutdown():
        self._rl_policy_publisher.publish(self._command)



    # def set_robot_initial_pose(self, initial_qs):
    #     self.initial_pose.joint_angles = initial_qs
    #     self._initial_pose_publisher.publish(initial_qs)


