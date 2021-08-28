from typing import Tuple, Union, List
from franka_cartesian_controller.msg import MotionPrimitiveParam
from franka_cartesian_controller import common
import geometry_msgs


class CommonParam(MotionPrimitiveParam):
    def __init__(
        self,
        task_frame_pos: Union[Tuple, List] = common.ZERO_POSITION,
        task_frame_quat: Union[Tuple, List] = common.IDENTITY_QUATERNION,
        target_force: Union[Tuple, List] = common.ZERO_WRENCH,
        kp: Union[Tuple, List] = common.OSC_CONTROLLER_STIFFNESS,
        damping_ratio: float = common.OSC_CONTROLLER_DAMPING_RATIO,
        *args,
        **kwds
    ):
        tf_pos = geometry_msgs.msg.Vector3(*task_frame_pos)
        # (w,x,y,z) ->(x,y,z,w)
        task_frame_quat = [task_frame_quat[1], task_frame_quat[2],task_frame_quat[3],task_frame_quat[0]]
        tf_quat = geometry_msgs.msg.Quaternion(*task_frame_quat)
        reference_frame = geometry_msgs.msg.Pose(tf_pos, tf_quat)
        force = geometry_msgs.msg.Vector3(*target_force[:3])
        torque = geometry_msgs.msg.Vector3(*target_force[3:])
        wrench = geometry_msgs.msg.Wrench(force, torque)
        if args:
            args = tuple(args) + (wrench, reference_frame, kp, damping_ratio)
        elif kwds:
            kwds.update(
                dict(
                    target_wrench=wrench,
                    reference_frame=reference_frame,
                    kp=kp,
                    damping_ratio=damping_ratio,
                )
            )
        else:
            args = ([], wrench, reference_frame, kp, damping_ratio)

        super().__init__(*args, **kwds)


class MoveToPoseParam(CommonParam):
    def __init__(
        self,
        target_pos: Union[Tuple, List],
        target_quat: Union[Tuple, List],
        linear_speed: float = common.POSE_LINEAR_SPEED,
        rotation_speed: float = common.POSE_ROTATION_SPEED,
        max_duration: float = common.POSE_MAX_DURATION,
        task_frame_pos: Union[Tuple, List] = common.ZERO_POSITION,
        task_frame_quat: Union[Tuple, List] = common.IDENTITY_QUATERNION,
        kp: Union[Tuple, List] = common.OSC_CONTROLLER_STIFFNESS,
        damping_ratio: float = common.OSC_CONTROLLER_DAMPING_RATIO,
    ):
        # TODO check velocity limit
        specific_params = [0] * (self.POSE_MAX_DURATION + 1)
        specific_params[self.POSE_GOAL_POSITION_X] = target_pos[0]
        specific_params[self.POSE_GOAL_POSITION_Y] = target_pos[1]
        specific_params[self.POSE_GOAL_POSITION_Z] = target_pos[2]
        specific_params[self.POSE_GOAL_QUATERNION_W] = target_quat[0]
        specific_params[self.POSE_GOAL_QUATERNION_X] = target_quat[1]
        specific_params[self.POSE_GOAL_QUATERNION_Y] = target_quat[2]
        specific_params[self.POSE_GOAL_QUATERNION_Z] = target_quat[3]
        specific_params[self.POSE_LINEAR_SPEED] = linear_speed
        specific_params[self.POSE_ROTATION_SPEED] = rotation_speed
        specific_params[self.POSE_MAX_DURATION] = max_duration

        super().__init__(
            task_frame_pos=task_frame_pos,
            task_frame_quat=task_frame_quat,
            kp=kp,
            damping_ratio=damping_ratio,
            specific_params=specific_params,
        )


class MoveToContactParam(CommonParam):
    def __init__(
        self,
        direction: Union[Tuple, List],
        speed: float,
        force_thresh: float,
        max_duration: float = common.CONTACT_MAX_DURATION,
        task_frame_pos: Union[Tuple, List] = common.ZERO_POSITION,
        task_frame_quat: Union[Tuple, List] = common.IDENTITY_QUATERNION,
        target_force: Union[Tuple, List] = common.ZERO_WRENCH,
        kp: Union[Tuple, List] = common.OSC_CONTROLLER_STIFFNESS,
        damping_ratio: float = common.OSC_CONTROLLER_DAMPING_RATIO,
        *args,
        **kwds
    ):

        specific_params = [0] * (self.CONTACT_MAX_DURATION + 1)
        specific_params[self.CONTACT_TRANSLATION_X] = direction[0]
        specific_params[self.CONTACT_TRANSLATION_Y] = direction[1]
        specific_params[self.CONTACT_TRANSLATION_Z] = direction[2]
        specific_params[self.CONTACT_ROTATION_X] = direction[3]
        specific_params[self.CONTACT_ROTATION_Y] = direction[4]
        specific_params[self.CONTACT_ROTATION_Z] = direction[5]
        specific_params[self.CONTACT_MOVE_SPEED] = speed
        specific_params[self.CONTACT_FORCE_THRESHOLD] = force_thresh
        specific_params[self.CONTACT_MAX_DURATION] = max_duration

        super().__init__(
            task_frame_pos=task_frame_pos,
            task_frame_quat=task_frame_quat,
            target_force=target_force,
            kp=kp,
            damping_ratio=damping_ratio,
            specific_params=specific_params,
        )


class MoveFixedDistanceParam(CommonParam):
    def __init__(
        self,
        direction: Union[Tuple, List],
        speed: float,
        target_distance: float,
        task_frame_pos: Union[Tuple, List] = common.ZERO_POSITION,
        task_frame_quat: Union[Tuple, List] = common.IDENTITY_QUATERNION,
        target_force: Union[Tuple, List] = common.ZERO_WRENCH,
        kp: Union[Tuple, List] = common.OSC_CONTROLLER_STIFFNESS,
        damping_ratio: float = common.OSC_CONTROLLER_DAMPING_RATIO,
        *args,
        **kwds
    ):
        specific_params = [0] * (self.DISTANCE_GOAL + 1)
        specific_params[self.DISTANCE_TRANSLATE_DIRECTION_X] = direction[0]
        specific_params[self.DISTANCE_TRANSLATE_DIRECTION_Y] = direction[1]
        specific_params[self.DISTANCE_TRANSLATE_DIRECTION_Z] = direction[2]
        specific_params[self.DISTANCE_ROTATE_AXIS_X] = direction[3]
        specific_params[self.DISTANCE_ROTATE_AXIS_Y] = direction[4]
        specific_params[self.DISTANCE_ROTATE_AXIS_Z] = direction[5]
        specific_params[self.DISTANCE_MOVE_SPEED] = speed
        specific_params[self.DISTANCE_GOAL] = target_distance
        super().__init__(
            task_frame_pos=task_frame_pos,
            task_frame_quat=task_frame_quat,
            target_force=target_force,
            kp=kp,
            damping_ratio=damping_ratio,
            specific_params=specific_params,
        )


class InsertByAdmittanceParam(CommonParam):
    def __init__(
        self,
        admittance_gain: Union[Tuple, List],
        target_pos: Union[Tuple, List],
        max_duration: float = common.INSERT_MAX_DURATION,
        task_frame_pos: Union[Tuple, List] = common.ZERO_POSITION,
        task_frame_quat: Union[Tuple, List] = common.IDENTITY_QUATERNION,
        target_force: Union[Tuple, List] = common.ZERO_WRENCH,
        kp: Union[Tuple, List] = common.OSC_CONTROLLER_STIFFNESS,
        damping_ratio: float = common.OSC_CONTROLLER_DAMPING_RATIO,
        *args,
        **kwds
    ):
        specific_params = [0] * (self.INSERT_MAX_DURATION + 1)
        specific_params[self.INSERT_ADMITTANCE_GAIN_X] = admittance_gain[0]
        specific_params[self.INSERT_ADMITTANCE_GAIN_Y] = admittance_gain[1]
        specific_params[self.INSERT_ADMITTANCE_GAIN_Z] = admittance_gain[2]
        specific_params[self.INSERT_ADMITTANCE_GAIN_RX] = admittance_gain[3]
        specific_params[self.INSERT_ADMITTANCE_GAIN_RY] = admittance_gain[4]
        specific_params[self.INSERT_ADMITTANCE_GAIN_RZ] = admittance_gain[5]
        specific_params[self.INSERT_GOAL_POS_X] = target_pos[0]
        specific_params[self.INSERT_GOAL_POS_Y] = target_pos[1]
        specific_params[self.INSERT_GOAL_POS_Z] = target_pos[2]
        specific_params[self.INSERT_MAX_DURATION] = max_duration
        super().__init__(
            task_frame_pos=task_frame_pos,
            task_frame_quat=task_frame_quat,
            target_force=target_force,
            kp=kp,
            damping_ratio=damping_ratio,
            specific_params=specific_params,
        )
