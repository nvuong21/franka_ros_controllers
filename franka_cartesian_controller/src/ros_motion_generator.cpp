#include <franka_cartesian_controller/MotionPrimitive.h>
#include <franka_cartesian_controller/MotionPrimitiveParam.h>
#include <franka_cartesian_controller/ros_motion_generator.h>
#include <pluginlib/class_list_macros.hpp>

namespace franka_cartesian_controller
{
using Param = MotionPrimitiveParam;

bool MotionGenerator::init(hardware_interface::RobotHW* robot_hw,
                           ros::NodeHandle& root_nh,
                           ros::NodeHandle& controller_nh)
{
  // Read .yaml parameters
  std::string arm_id;
  if (!controller_nh.getParam("arm_id", arm_id))
  {
    ROS_INFO("Could not read parameter arm_id, setting to panda");
    arm_id = "panda";
  }

  std::vector<std::string> joint_names;
  if (!controller_nh.getParam("joint_names", joint_names))
  {
    ROS_ERROR("Could not read joint names");
    return false;
  }

  // default controller gain
  std::vector<double> kp_std, kp_nullspace_std;
  double damping_ratio;
  if (!controller_nh.getParam("gain/stiffness", kp_std))
  {
    ROS_ERROR("Could not read stiffness value");
    return false;
  }
  if (!controller_nh.getParam("gain/damping_ratio", damping_ratio))
  {
    ROS_INFO("Could not read damping ratio value, setting to default value 1");
    damping_ratio = 1.;
  }
  Vector6d kp = Vector6d::Map(kp_std.data());
  if (!controller_nh.getParam("gain/nullspace_stiffness", kp_nullspace_std))
  {
    ROS_ERROR("Could not read nullspace stiffness value");
    return false;
  }
  Vector7d kp_nullspace = Vector7d::Map(kp_nullspace_std.data());

  // publish rate
  double rate;
  if (!controller_nh.getParam("publish_rate", rate))
  {
    ROS_INFO("Could not read publish rate, setting to default 500Hz");
    rate = 500;
  }
  publish_rate_ = franka_hw::TriggerRate(rate);

  // joint handles
  auto* effort_joint_interface =
      robot_hw->get<hardware_interface::EffortJointInterface>();
  if (effort_joint_interface == nullptr)
  {
    ROS_ERROR_STREAM("Error getting joint interface");
    return false;
  }
  for (size_t i = 0; i < 7; i++)
  {
    try
    {
      joint_handles_.push_back(
          effort_joint_interface->getHandle(joint_names[i]));
    }
    catch (hardware_interface::HardwareInterfaceException& ex)
    {
      ROS_ERROR_STREAM("Exception getting model handle: " << ex.what());
      return false;
    }
  }
  // state interface
  auto* state_interface = robot_hw->get<franka_hw::FrankaStateInterface>();
  if (state_interface == nullptr)
  {
    ROS_ERROR_STREAM("Error getting state interface");
    return false;
  }
  try
  {
    state_handle_ = std::make_shared<franka_hw::FrankaStateHandle>(
        state_interface->getHandle(arm_id + "_robot"));
  }
  catch (hardware_interface::HardwareInterfaceException& ex)
  {
    ROS_ERROR_STREAM("Exception getting state handle: " << ex.what());
    return false;
  }
  // model interface
  auto* model_interface = robot_hw->get<franka_hw::FrankaModelInterface>();
  if (model_interface == nullptr)
  {
    ROS_ERROR_STREAM("Error getting model interface");
    return false;
  }
  try
  {
    model_handle_ = std::make_shared<franka_hw::FrankaModelHandle>(
        model_interface->getHandle(arm_id + "_model"));
  }
  catch (hardware_interface::HardwareInterfaceException& ex)
  {
    ROS_ERROR_STREAM("Exception getting model handle: " << ex.what());
    return false;
  }

  // force torque sensor interface
  bool hasFtSensor = false;
  // get force torque sensor name
  std::string ft_sensor_name = "raw";
  if (!root_nh.getParam("/franka_control/force_torque_sensor/topic",
                        ft_sensor_name))
  {
    ROS_INFO_STREAM(
        "Can't find ft sensor name, setting to default: " << ft_sensor_name);
  }
  auto* ft_sensor_interface =
      robot_hw->get<hardware_interface::ForceTorqueSensorInterface>();
  try
  {
    ft_sensor_handle_ =
        std::make_shared<hardware_interface::ForceTorqueSensorHandle>(
            ft_sensor_interface->getHandle(ft_sensor_name));
    hasFtSensor = true;
  }
  catch (hardware_interface::HardwareInterfaceException& ex)
  {
    ROS_WARN_STREAM("Exception getting model handle: " << ex.what());
  }

  // initialize controller
  if (hasFtSensor)
  {
    controller_ = std::make_shared<OperationalSpaceController>(
        state_handle_, model_handle_, ft_sensor_handle_, kp, damping_ratio,
        kp_nullspace);
  }
  else
  {
    controller_ = std::make_shared<OperationalSpaceController>(
        state_handle_, model_handle_, kp, damping_ratio, kp_nullspace);
  }

  hold_motion_ptr_ =
      std::make_shared<motion_primitive::MoveToPose>(controller_);
  // services
  run_motion_primitive_service_ = controller_nh.advertiseService(
      "run_motion_primitive", &MotionGenerator::runMotionPrimitive, this);
  reset_controller_service_ = controller_nh.advertiseService(
      "reset_controller", &MotionGenerator::resetController, this);
  reset_offset_force_service_ = controller_nh.advertiseService(
      "reset_offset_force", &MotionGenerator::resetOffsetForce, this);
  set_reference_joint_service_ = controller_nh.advertiseService(
      "set_reference_joint", &MotionGenerator::setReferenceJointNullspace,
      this);

  // state publisher
  controller_state_publisher_.init(controller_nh, "controller_state", 1);
  eef_task_publisher_.init(controller_nh, "eef_state_task", 1);
  mp_status_publisher_.init(controller_nh, "mp_status", 1);
  // subscriber
  return true;
}
void MotionGenerator::starting(const ros::Time& time)
{
  // update time data
  TimeData time_data;
  time_data.time = time;
  time_data.uptime = ros::Time(0.0);
  time_data_.initRT(time_data);
  // initialize controller
  controller_->start();

  // hole motion primitive
  setHoldMotionPrimitive();

  //
  motion_primitive_status_ = MotionPrimitiveStatus::SUCCESS;
}
void MotionGenerator::update(const ros::Time& time, const ros::Duration& period)
{
  // get curretn motion primtive
  curr_motion_box_.get(curr_motion_ptr_);

  // if (debug_rate_()) ROS_DEBUG_STREAM("time of box ptr " <<
  // curr_motion_ptr_->getMotionTime());

  old_time_data_ = *(time_data_.readFromRT());

  // update time data
  TimeData time_data;
  time_data.time = time;      // Cache current time
  time_data.period = period;  // Cache current control period
  time_data.uptime =
      old_time_data_.uptime + period;  // Update controller uptime
  time_data_.writeFromNonRT(time_data);

  // update motion primitive
  // NOTE the motion primitive should handle the case when status
  // is SUCCESS or FAIL
  Vector7d tau_cmd = curr_motion_ptr_->step(period.toSec());
  motion_primitive_status_ = curr_motion_ptr_->getMotionStatus();

  // write to hardware
  for (size_t i = 0; i < 7; i++)
  {
    joint_handles_[i].setCommand(tau_cmd(i));
  }

  // publish state
  publish();

  ROS_DEBUG_STREAM_THROTTLE(
      1, "Cycle time " << (ros::Time::now() - time_data.time).toSec() * 1000);
  ROS_DEBUG_STREAM_THROTTLE(1, "Period " << period.toSec());
}

void MotionGenerator::setHoldMotionPrimitive()
{
  motion_primitive::MoveToPose motion(controller_);

  // set target to current robot state
  franka::RobotState robot_state = state_handle_->getRobotState();
  Eigen::Affine3d Tee(Eigen::Matrix4d::Map(robot_state.O_T_EE.data()));
  Vector3d target_pos = Tee.translation();
  Quaterniond target_quat;
  target_quat = Tee.linear();
  motion.setParam(target_pos, target_quat);

  *hold_motion_ptr_ = motion;
  curr_motion_box_.set(hold_motion_ptr_);
}

void MotionGenerator::publish()
{
  // calculate eef state in task frame
  Vector3d task_frame_pos;
  Quaterniond task_frame_quat;
  Matrix3d inv_task_frame_rotation;
  curr_motion_ptr_->getTaskFrame(task_frame_pos, task_frame_quat);
  Vector3d pt;
  Quaterniond qt;
  Vector6d vt, ft;

  // TODO check if pt is zeros, or qt is identity quaternion
  inv_task_frame_rotation = task_frame_quat.inverse();
  Eigen::Affine3d task_frame, eef_frame;
  task_frame.translation() = task_frame_pos;
  task_frame.linear() = task_frame_quat.toRotationMatrix();
  eef_frame.translation() = controller_->getPositionFeedback();
  eef_frame.linear() = controller_->getOrientationFeedback().toRotationMatrix();
  Eigen::Affine3d eef_task = task_frame.inverse() * eef_frame;
  pt = eef_task.translation();
  qt = eef_task.linear();
  Vector3d eat = eef_task.linear().eulerAngles(0, 1, 2);
  vt.head(3) =
      inv_task_frame_rotation * controller_->getVelocityFeedback().head(3);
  vt.tail(3) =
      inv_task_frame_rotation * controller_->getVelocityFeedback().tail(3);
  ft.head(3) =
      inv_task_frame_rotation * controller_->getForceFeedback().head(3);
  ft.tail(3) =
      inv_task_frame_rotation * controller_->getForceFeedback().tail(3);

  // controller state
  // if (publish_rate_())
  // {

  // }
  if (controller_state_publisher_.trylock())
  {
    auto& msg = controller_state_publisher_.msg_;
    msg.header.stamp = time_data_.readFromRT()->time;
    msg.uptime = time_data_.readFromRT()->uptime.toSec();
    controller_->getPositionFeedback(msg.current.position);
    controller_->getOrientationFeedback(msg.current.quaternion);
    controller_->getEulerAnglesFeedback(msg.current.euler_angles);
    controller_->getVelocityFeedback(msg.current.velocity);
    controller_->getForceFeedback(msg.current.force);
    controller_->getPositionCommand(msg.desired.position);
    controller_->getOrientationCommand(msg.desired.quaternion);
    controller_->getEulerAnglesCommand(msg.desired.euler_angles);
    controller_->getVelocityCommand(msg.desired.velocity);
    controller_->getForceCommand(msg.desired.force);
    controller_->getPositionControlError(msg.position_control_error);
    controller_->getInternalForceMeasure(msg.internal_force_data);
    controller_->getJointPosition(msg.joint_position);
    controller_state_publisher_.unlockAndPublish();
  }
  if (eef_task_publisher_.trylock())
  {
    auto& msg = eef_task_publisher_.msg_;
    msg.header.stamp = time_data_.readFromNonRT()->time;
    msg.uptime = time_data_.readFromRT()->uptime.toSec();

    // Vector3d::Map(&msg.state.position[0], pt.size()) = pt;
    // Vector6d::Map(&msg.state.velocity[0], vt.size()) = vt;
    // Vector6d::Map(&msg.state.force[0], ft.size()) = pt;

    eigen_utils::mapEigenToStdVector<Vector3d>(msg.state.position,
                                               eef_task.translation());
    eigen_utils::mapEigenToStdVector<Vector6d>(msg.state.velocity, vt);
    eigen_utils::mapEigenToStdVector<Vector6d>(msg.state.force, ft);
    msg.state.quaternion.clear();
    msg.state.quaternion.push_back(qt.w());
    msg.state.quaternion.push_back(qt.x());
    msg.state.quaternion.push_back(qt.y());
    msg.state.quaternion.push_back(qt.z());
    eigen_utils::mapEigenToStdVector<Vector3d>(msg.state.euler_angles, eat);
    eef_task_publisher_.unlockAndPublish();
  }
  if (mp_status_publisher_.trylock())
  {
    auto& msg = mp_status_publisher_.msg_;
    msg.header.stamp = time_data_.readFromNonRT()->time;
    msg.uptime = time_data_.readFromNonRT()->uptime.toSec();
    msg.type = curr_motion_ptr_->getType();
    msg.status = motion_primitive_status_;
    msg.description = curr_motion_ptr_->getDescription();
    mp_status_publisher_.unlockAndPublish();
  }
}

bool MotionGenerator::resetController(std_srvs::TriggerRequest& req,
                                      std_srvs::TriggerResponse& res)
{
  ROS_DEBUG("MotionGenerator: receive resetController request");
  // first stop motion
  ROS_DEBUG("MotionGenerator: trying to stop controller");
  MotionPrimitivePtr motion_ptr =
      std::make_shared<motion_primitive::StopRobot>(controller_);

  if (motion_primitive_status_ != MotionPrimitiveStatus::EXECUTING)
  {
    try
    {
      curr_motion_box_.set(motion_ptr);
      // wait until motion is finished
      ros::Rate r(1000);
      while (motion_ptr->getMotionStatus() == MotionPrimitiveStatus::EXECUTING)
      {
        r.sleep();
      }
      ROS_DEBUG("MotionGenerator: stopped controller");

      // start controller
      controller_->start();
      ROS_DEBUG("MotionGenerator: started controller");
      // finnal set hold motion
      setHoldMotionPrimitive();

      return true;
    }
    catch (const std::exception& ex)
    {
      ROS_ERROR_STREAM(ex.what());
      res.message = ex.what();
      return false;
    }
  }
  else
  {
    ROS_ERROR_STREAM(
        "MotionGenerator: request aborted, there is a running motion "
        << "primitive");
    res.message = "request aborted, there is a running motion primitive";
    return false;
  }
}

bool MotionGenerator::runMotionPrimitive(RunMotionPrimitiveRequest& req,
                                         RunMotionPrimitiveResponse& res)
{
  ROS_DEBUG_STREAM("MotionGenerator: receive runMotionPrimitive request");

  Param mp_param = req.motion.params;
  auto specific_params = mp_param.specific_params;
  // common parameters
  Vector6d target_force;
  target_force << mp_param.target_wrench.force.x,
      mp_param.target_wrench.force.y, mp_param.target_wrench.force.z,
      mp_param.target_wrench.torque.x, mp_param.target_wrench.torque.y,
      mp_param.target_wrench.torque.z;

  Vector3d task_frame_pos;
  task_frame_pos << mp_param.reference_frame.position.x,
      mp_param.reference_frame.position.y, mp_param.reference_frame.position.z;

  Quaterniond task_frame_quat(mp_param.reference_frame.orientation.w,
                              mp_param.reference_frame.orientation.x,
                              mp_param.reference_frame.orientation.y,
                              mp_param.reference_frame.orientation.z);

  Vector6d kp;
  kp = Vector6d::Map(mp_param.kp.data());
  double damping_ratio = mp_param.damping_ratio;

  // motion primtiive
  MotionPrimitivePtr motion_ptr;
  bool isRequestValid = true;

  switch (req.motion.type)
  {
  case MotionPrimitive::MOVE_TO_POSE:
  {
    ROS_DEBUG_STREAM(
        "MotionGenerator: receive runMotionPrimitive request of type "
        "MoveToPose");
    Vector3d target_pos_task;
    target_pos_task << specific_params[Param::POSE_GOAL_POSITION_X],
        specific_params[Param::POSE_GOAL_POSITION_Y],
        specific_params[Param::POSE_GOAL_POSITION_Z];

    Quaterniond target_quat_task(
        specific_params[Param::POSE_GOAL_QUATERNION_W],
        specific_params[Param::POSE_GOAL_QUATERNION_X],
        specific_params[Param::POSE_GOAL_QUATERNION_Y],
        specific_params[Param::POSE_GOAL_QUATERNION_Z]);

    double linear_speed = specific_params[Param::POSE_LINEAR_SPEED];
    double rotation_speed = specific_params[Param::POSE_ROTATION_SPEED];
    double max_duration = specific_params[Param::POSE_MAX_DURATION];
    // init motion primitive
    // motion_primitive::MoveToPoseAccurate motion(controller_, kp, damping_ratio);
    motion_primitive::MoveToPose motion(controller_, kp, damping_ratio);
    motion.setParam(target_pos_task, target_quat_task, linear_speed,
                    rotation_speed, max_duration, task_frame_pos,
                    task_frame_quat);
    // motion_ptr = std::make_shared<motion_primitive::MoveToPoseAccurate>(motion);
    motion_ptr = std::make_shared<motion_primitive::MoveToPose>(motion);
  }
  break;
  case MotionPrimitive::MOVE_TO_POSE_ACCURATE:
  {
    ROS_DEBUG_STREAM(
        "MotionGenerator: receive runMotionPrimitive request of type "
        "MoveToPose");
    Vector3d target_pos_task;
    target_pos_task << specific_params[Param::POSE_GOAL_POSITION_X],
        specific_params[Param::POSE_GOAL_POSITION_Y],
        specific_params[Param::POSE_GOAL_POSITION_Z];

    Quaterniond target_quat_task(
        specific_params[Param::POSE_GOAL_QUATERNION_W],
        specific_params[Param::POSE_GOAL_QUATERNION_X],
        specific_params[Param::POSE_GOAL_QUATERNION_Y],
        specific_params[Param::POSE_GOAL_QUATERNION_Z]);

    double linear_speed = specific_params[Param::POSE_LINEAR_SPEED];
    double rotation_speed = specific_params[Param::POSE_ROTATION_SPEED];
    double max_duration = specific_params[Param::POSE_MAX_DURATION];
    // init motion primitive
    motion_primitive::MoveToPoseAccurate motion(controller_, kp, damping_ratio);
    // motion_primitive::MoveToPose motion(controller_, kp, damping_ratio);
    motion.setParam(target_pos_task, target_quat_task, linear_speed,
                    rotation_speed, max_duration, task_frame_pos,
                    task_frame_quat);
    motion_ptr = std::make_shared<motion_primitive::MoveToPoseAccurate>(motion);
    // motion_ptr = std::make_shared<motion_primitive::MoveToPose>(motion);
  }
  break;
  case MotionPrimitive::MOVE_TO_CONTACT:
  {
    Vector6d direction;
    direction << specific_params[Param::CONTACT_TRANSLATION_X],
        specific_params[Param::CONTACT_TRANSLATION_Y],
        specific_params[Param::CONTACT_TRANSLATION_Z],
        specific_params[Param::CONTACT_ROTATION_X],
        specific_params[Param::CONTACT_ROTATION_Y],
        specific_params[Param::CONTACT_ROTATION_Z];

    double speed = specific_params[Param::CONTACT_MOVE_SPEED];
    double force_thresh = specific_params[Param::CONTACT_FORCE_THRESHOLD];
    double max_duration = specific_params[Param::CONTACT_MAX_DURATION];
    // init motion primitive
    motion_primitive::MoveToContact motion(controller_, kp, damping_ratio);
    motion.setParam(direction, target_force, speed, force_thresh, max_duration,
                    task_frame_pos, task_frame_quat);
    motion_ptr = std::make_shared<motion_primitive::MoveToContact>(
        motion);  // use copy constructor
    // motion_ptr->ping();
  }
  break;
  case MotionPrimitive::MOVE_FIXED_DISTANCE:
  {
    Vector6d direction;
    direction << specific_params[Param::DISTANCE_TRANSLATE_DIRECTION_X],
        specific_params[Param::DISTANCE_TRANSLATE_DIRECTION_Y],
        specific_params[Param::DISTANCE_TRANSLATE_DIRECTION_Z],
        specific_params[Param::DISTANCE_ROTATE_AXIS_X],
        specific_params[Param::DISTANCE_ROTATE_AXIS_Y],
        specific_params[Param::DISTANCE_ROTATE_AXIS_Z];

    double speed = specific_params[Param::DISTANCE_MOVE_SPEED];
    double target_distance = specific_params[Param::DISTANCE_GOAL];
    motion_primitive::MoveFixedDistance motion(controller_, kp, damping_ratio);
    motion.setParam(direction, target_force, speed, target_distance,
                    task_frame_pos, task_frame_quat);
    motion_ptr = std::make_shared<motion_primitive::MoveFixedDistance>(motion);
  }
  break;

  case MotionPrimitive::INSERT_BY_ADMITTANCE:
  {
    Vector6d admittance_gain;
    admittance_gain << specific_params[Param::INSERT_ADMITTANCE_GAIN_X],
        specific_params[Param::INSERT_ADMITTANCE_GAIN_Y],
        specific_params[Param::INSERT_ADMITTANCE_GAIN_Z],
        specific_params[Param::INSERT_ADMITTANCE_GAIN_RX],
        specific_params[Param::INSERT_ADMITTANCE_GAIN_RY],
        specific_params[Param::INSERT_ADMITTANCE_GAIN_RZ];

    Vector3d goal_pos;
    goal_pos << specific_params[Param::INSERT_GOAL_POS_X],
        specific_params[Param::INSERT_GOAL_POS_Y],
        specific_params[Param::INSERT_GOAL_POS_Z];

    double max_duration = specific_params[Param::INSERT_MAX_DURATION];
    motion_primitive::InsertByAdmittance motion(controller_, kp, damping_ratio);
    motion.setParam(admittance_gain, goal_pos, target_force, task_frame_pos,
                    task_frame_quat, max_duration);
    motion_ptr = std::make_shared<motion_primitive::InsertByAdmittance>(motion);
  }

  break;
  default:
    isRequestValid = false;
    break;
  }

  if (!isRequestValid)
  {
    setHoldMotionPrimitive();
    ROS_ERROR_STREAM("The request motion primitive type is invalid "
                     << req.motion.type << ", holding current position");
    return false;
  }

  // update current executing motion primitive if motion primitive has finished
  if (motion_primitive_status_ != MotionPrimitiveStatus::EXECUTING)
  {
    try
    {
      curr_motion_box_.set(motion_ptr);
      // wait until motion is finished
      ros::Rate r(1000);
      while (motion_ptr->getMotionStatus() == MotionPrimitiveStatus::EXECUTING)
      {
        r.sleep();
      }
      // res.exec_time = motion_ptr->getTerminationTime();
      if (motion_ptr->getMotionStatus() == MotionPrimitiveStatus::SUCCESS)
      {
        res.success = true;
      }
      else
      {
        res.success = false;
      }
      res.exec_time = motion_ptr->getTerminationTime();
      ROS_DEBUG("MotionGenerator: done executing runMotionPrimitiveRequest");
      return true;
    }
    catch (const std::exception& ex)
    {
      ROS_ERROR_STREAM(ex.what());
      return false;
    }
  }
  else
  {
    ROS_ERROR_STREAM(
        "Requested motion cannot be executed because another motion primitive "
        "is running");
    return false;
  }
}

}  // namespace franka_cartesian_controller

PLUGINLIB_EXPORT_CLASS(franka_cartesian_controller::MotionGenerator,
                       controller_interface::ControllerBase)
