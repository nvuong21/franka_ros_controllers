#include <franka_cartesian_controller/tuning_controller.h>
#include <pluginlib/class_list_macros.h>

namespace franka_cartesian_controller
{
bool TuningController::init(hardware_interface::RobotHW* robot_hw,
                            ros::NodeHandle& root_nh,
                            ros::NodeHandle& controller_nh)
{
  // read yaml
  std::string arm_id;
  std::vector<std::string> joint_names;
  std::vector<double> kP_vec, kP_nullspace_vec, pos_default_vec, pos_pos_x_vec,
      pos_pos_y_vec, pos_neg_x_vec, pos_neg_y_vec, pos_neg_z_vec;
  double gain_ratio;
  controller_nh.getParam("arm_id", arm_id);
  controller_nh.getParam("joint_names", joint_names);
  controller_nh.getParam("gain/P", kP_vec);
  controller_nh.getParam("gain/ratio", gain_ratio);
  controller_nh.getParam("gain/P_nullspace", kP_nullspace_vec);
  controller_nh.getParam("position_default", pos_default_vec);
  controller_nh.getParam("position_pos_x", pos_pos_x_vec);
  controller_nh.getParam("position_pos_y", pos_pos_y_vec);
  controller_nh.getParam("position_neg_x", pos_neg_x_vec);
  controller_nh.getParam("position_neg_y", pos_neg_y_vec);
  controller_nh.getParam("position_neg_z", pos_neg_z_vec);
  // default gain
  Vector6d kP = Vector6d::Map(kP_vec.data());
  Vector7d kP_nullspace = Vector7d::Map(kP_nullspace_vec.data());
  // position for tuning
  position_default_ = Vector3d::Map(pos_default_vec.data());
  position_pos_x_ = Vector3d::Map(pos_pos_x_vec.data());
  position_pos_y_ = Vector3d::Map(pos_pos_y_vec.data());
  position_neg_x_ = Vector3d::Map(pos_neg_x_vec.data());
  position_neg_y_ = Vector3d::Map(pos_neg_y_vec.data());
  position_neg_z_ = Vector3d::Map(pos_neg_z_vec.data());

  // hardware handle
  auto* effort_joint_interface =
      robot_hw->get<hardware_interface::EffortJointInterface>();
  for (size_t i = 0; i < 7; i++)
  {
    joint_handles_.push_back(effort_joint_interface->getHandle(joint_names[i]));
  }
  auto* state_interface = robot_hw->get<franka_hw::FrankaStateInterface>();
  state_handle_ = std::make_shared<franka_hw::FrankaStateHandle>(
      state_interface->getHandle(arm_id + "_robot"));
  auto* model_interface = robot_hw->get<franka_hw::FrankaModelInterface>();
  model_handle_ = std::make_shared<franka_hw::FrankaModelHandle>(
      model_interface->getHandle(arm_id + "_model"));

  // force torque sensor interface
  bool hasFtSensor = false;
  // get force torque sensor name
  std::string ft_sensor_name = "raw";
  root_nh.getParam("/franka_control/force_torque_sensor/topic", ft_sensor_name);

  auto* ft_sensor_interface =
      robot_hw->get<hardware_interface::ForceTorqueSensorInterface>();
  if (ft_sensor_interface == nullptr)
  {
    ROS_INFO(
        "Can't force torque interface, using robot internal sensing instead");
  }
  else
  {
    ft_sensor_handle_ =
        std::make_shared<hardware_interface::ForceTorqueSensorHandle>(
            ft_sensor_interface->getHandle(ft_sensor_name));
    hasFtSensor = true;
  }

  // initialize controller
  ROS_DEBUG_STREAM("intialized controller with kp "
                   << kP.transpose() << " gain_ratio " << gain_ratio
                   << " kp_nullspace " << kP_nullspace.transpose());
  if (hasFtSensor)
  {
    controller_ = std::make_shared<os_controller::OperationalSpaceController>(
        state_handle_, model_handle_, ft_sensor_handle_, kP, gain_ratio,
        kP_nullspace);
  }
  else
  {
    controller_ = std::make_shared<os_controller::OperationalSpaceController>(
        state_handle_, model_handle_, kP, gain_ratio, kP_nullspace);
  }
  // motion primitive
  move_to_pose_motion_ =
      std::make_shared<motion_primitive::MoveToPose>(controller_);
  move_to_contact_motion_ =
      std::make_shared<motion_primitive::MoveToContact>(controller_);

  // dynamic reconfigure
  dynamic_reconfigure_node_ = ros::NodeHandle("dynamic_reconfigure_node");
  dynamic_server_tuning_params_.reset(
      new dynamic_reconfigure::Server<
          franka_cartesian_controller::TuningControllerConfig>(
          dynamic_reconfigure_node_));
  dynamic_server_tuning_params_->setCallback(
      boost::bind(&TuningController::tuningParamCallback, this, _1, _2));
  return true;
}

void TuningController::starting(const ros::Time&)
{
  // start controller
  controller_->start();
  // initialize motion primitive to move to default position
  // motion_primitive::MoveToPose motion(controller_);
  // motion.setParam(position_default_, quat_default_);
  // move_to_pose_motion_ =
  // std::make_shared<motion_primitive::MoveToPose>(motion);

  // set default server params
  Vector6d controller_gain = controller_->getStiffnessVector();
  server_kP_linear_ = controller_gain.head(3);
  server_operation_type_ = 0;
  active_operation_type_ = 0;

  isMotionFinished_ = false;
  isMoveTunePosition_ = false;
  isContact_ = false;
  isReset_ = true;
  initMotion_ = false;
}
void TuningController::update(const ros::Time&, const ros::Duration& period)
{
  Vector7d tau_cmd;
  // TODO switch operation
  if (active_operation_type_ != server_operation_type_)
  {
    // if motion is not finished then wait until it's finished
    if (!initMotion_)
    {
      isReset_ = false;
      // if do tuning then reset states
      if (server_operation_type_ != 0)
      {
        isMoveTunePosition_ = false;
        isContact_ = false;
        // only need to reset when the current motion is not 0
        if (active_operation_type_ == 0)
          isReset_ = true;
      }

      active_operation_type_ = server_operation_type_;
    }
  }
  // TODO specific operations
  if (active_operation_type_ == 0)
  {
    if (!isReset_)
    {
      resetOperation();
    }
    else
    {
      ROS_DEBUG_ONCE("Move to default position");
      moveToDefault();
    }
    tau_cmd = move_to_pose_motion_->step(period.toSec());
    // update motion status
    motion_primitive::MotionPrimitiveStatus status =
        move_to_pose_motion_->getMotionStatus();
    if (status != motion_primitive::MotionPrimitiveStatus::EXECUTING)
    {
      isMotionFinished_ = true;
    }
  }
  else if (active_operation_type_ == 1)
  {
    tau_cmd.setZero();
  }
  else if (active_operation_type_ == 2)
  {
    tau_cmd.setZero();
  }
  else if (active_operation_type_ == 3)
  {
    // fisrt reset motion
    if (!isReset_)
    {
      resetOperation();
      tau_cmd = move_to_pose_motion_->step(period.toSec());
    }
    // move to pretune position and reset force
    if (isReset_ && !isMoveTunePosition_)
    {
      ROS_DEBUG_ONCE("Move to pre-tune position");
      moveToPreTunePosition();
      tau_cmd = move_to_pose_motion_->step(period.toSec());
    }
    // move to contact
    if (isReset_ && isMoveTunePosition_)
    {
      moveToContact();
      tau_cmd = move_to_contact_motion_->step(period.toSec());
    }
  }

  for (size_t i = 0; i < 7; i++)
  {
    joint_handles_[i].setCommand(tau_cmd(i));
  }
}

void TuningController::tuningParamCallback(
    franka_cartesian_controller::TuningControllerConfig& config, uint32_t level)
{
  // set gain target
  server_kP_linear_ << config.px, config.py, config.pz;
  // set which axis to tune
  server_operation_type_ = config.axis;
  ROS_DEBUG("Receive dynamic reconfigure params");
  ROS_DEBUG_STREAM("kP_linear: " << server_kP_linear_.transpose());
  ROS_DEBUG_STREAM("operation_type: " << server_operation_type_);
}

void TuningController::resetOperation()
{
  // get lock init motion
  if (!initMotion_)
  {
    motion_primitive::MoveToPose motion(controller_);
    Vector3d eef_pos = controller_->getPositionFeedback();
    Quaterniond eef_quat = controller_->getOrientationFeedback();
    Vector3d reset_pos;
    reset_pos << eef_pos(0), eef_pos(1), eef_pos(2) + 0.05;
    motion.setParam(eef_pos, eef_quat);
    move_to_pose_motion_ =
        std::make_shared<motion_primitive::MoveToPose>(motion);
    initMotion_ = true;
  }
  if (move_to_pose_motion_->isDone())
  {
    isReset_ = true;
    initMotion_ = false;  // release initMotion
  }
}

void TuningController::moveToDefault()
{
  if (!initMotion_)
  {
    motion_primitive::MoveToPose motion(controller_);
    motion.setParam(position_default_, quat_default_);
    move_to_pose_motion_ =
        std::make_shared<motion_primitive::MoveToPose>(motion);
    initMotion_ = true;
  }
  if (move_to_pose_motion_->isDone())
  {
    initMotion_ = false;  // release initMotion
  }
}

void TuningController::moveToPreTunePosition() {}

void TuningController::moveToContact() {}

}  // namespace franka_cartesian_controller
PLUGINLIB_EXPORT_CLASS(franka_cartesian_controller::TuningController,
                       controller_interface::ControllerBase)
