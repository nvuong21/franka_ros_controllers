#include <franka_cartesian_controller/tuning_controller.h>
#include <pluginlib/class_list_macros.h>
#include <behaviortree_cpp_v3/bt_factory.h>


namespace BT
{
OneStepDelayNode::OneStepDelayNode(const std::string& name)
    : DecoratorNode(name, {})
{
  setRegistrationID("OneStepDelay");
  _step = 0;
}

NodeStatus OneStepDelayNode::tick()
{
  setStatus(NodeStatus::RUNNING);

  if (_step == 0)
  {
    const NodeStatus child_state = child_node_->executeTick();
    switch (child_state)
    {
    case NodeStatus::SUCCESS:
    {
      _step = 1;
      return NodeStatus::FAILURE;
    }

    case NodeStatus::FAILURE:
    {
      return NodeStatus::FAILURE;
    }

    case NodeStatus::RUNNING:
    {
      return NodeStatus::RUNNING;
    }

    default:
    {
      throw LogicError("A child node must never return IDLE");
    }
    }
  }
  else
  {
    _step = 0;
    return NodeStatus::SUCCESS;
  }
}
}  // namespace BT

namespace franka_cartesian_controller
{
bool TuningController::init(hardware_interface::RobotHW* robot_hw,
                            ros::NodeHandle& root_nh,
                            ros::NodeHandle& controller_nh)
{
  // read yaml
  std::string arm_id, bt_path;
  std::vector<std::string> joint_names;
  std::vector<double> kP_vec, kP_nullspace_vec, pos_default_vec, pos_pos_x_vec,
      pos_pos_y_vec, pos_neg_x_vec, pos_neg_y_vec, pos_neg_z_vec;
  double gain_ratio;
  controller_nh.getParam("arm_id", arm_id);
  controller_nh.getParam("joint_names", joint_names);
  controller_nh.getParam("gain/P", kP_vec);
  controller_nh.getParam("gain/ratio", gain_ratio);
  controller_nh.getParam("gain/P_nullspace", kP_nullspace_vec);
  // controller_nh.getParam("position_default", pos_default_vec);
  // controller_nh.getParam("position_pos_x", pos_pos_x_vec);
  // controller_nh.getParam("position_pos_y", pos_pos_y_vec);
  // controller_nh.getParam("position_neg_x", pos_neg_x_vec);
  // controller_nh.getParam("position_neg_y", pos_neg_y_vec);
  // controller_nh.getParam("position_neg_z", pos_neg_z_vec);
  controller_nh.getParam("bt_path", bt_path);
  controller_nh.setParam("reset_height", reset_height_);

  // default gain
  Vector6d kP = Vector6d::Map(kP_vec.data());
  Vector7d kP_nullspace = Vector7d::Map(kP_nullspace_vec.data());
  // position for tuning
  // position_default_ = Vector3d::Map(pos_default_vec.data());
  // position_pos_x_ = Vector3d::Map(pos_pos_x_vec.data());
  // position_pos_y_ = Vector3d::Map(pos_pos_y_vec.data());
  // position_neg_x_ = Vector3d::Map(pos_neg_x_vec.data());
  // position_neg_y_ = Vector3d::Map(pos_neg_y_vec.data());
  // position_neg_z_ = Vector3d::Map(pos_neg_z_vec.data());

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
      std::bind(&TuningController::tuningParamCallback, this,
                std::placeholders::_1, std::placeholders::_2));

  // behavior tree
  BehaviorTreeFactory factory;
  // register bt nodes
  factory.registerNodeType<OneStepDelayNode>("OneStepDelay");
  factory.registerSimpleCondition(
      "SetRequest", std::bind(&TuningController::btSetRequest, this));
  factory.registerSimpleCondition(
      "IsMotionRunning", std::bind(&TuningController::btIsMotionRunning, this));
  // move to pose
  PortsList mtp_input_ports = {
      InputPort<Vector3d>("target_pos"), InputPort<Quaterniond>("target_quat"),
      InputPort<double>("linear_speed"), InputPort<double>("rotation_speed"),
      InputPort<double>("max_time")};
  factory.registerSimpleCondition(
      "InitializeMoveToPose",
      std::bind(&TuningController::btInitializeMoveToPose, this,
                std::placeholders::_1),
      mtp_input_ports);
  factory.registerSimpleCondition(
      "StepMoveToPose", std::bind(&TuningController::btStepMoveToPose, this));
  factory.registerSimpleCondition(
      "IsDoneMoveToPose",
      std::bind(&TuningController::btIsDoneMoveToPose, this));
  // move to contact
  PortsList mtc_input_ports = {
      InputPort<Vector3d>("axis"), InputPort<std::string>("motion_type"),
      InputPort<double>("speed"), InputPort<double>("force_thresh"),
      InputPort<double>("max_time")};
  factory.registerSimpleCondition(
      "InitializeMoveToContact",
      std::bind(&TuningController::btInitializeMoveToContact, this,
                std::placeholders::_1),
      mtc_input_ports);
  factory.registerSimpleCondition(
      "StepMoveToContact",
      std::bind(&TuningController::btStepMoveToContact, this));
  factory.registerSimpleCondition(
      "IsDoneMoveToContact",
      std::bind(&TuningController::btIsDoneMoveToContact, this));
  factory.registerSimpleCondition(
      "NeedReset", std::bind(&TuningController::btNeedReset, this));
  factory.registerSimpleCondition(
      "CheckTuneX", std::bind(&TuningController::btCheckTuneX, this));
  factory.registerSimpleCondition(
      "CheckTuneY", std::bind(&TuningController::btCheckTuneY, this));
  factory.registerSimpleCondition(
      "CheckTuneZ", std::bind(&TuningController::btCheckTuneZ, this));
  factory.registerSimpleCondition(
      "CheckDefault", std::bind(&TuningController::btCheckDefault, this));

  bt_ = factory.createTreeFromFile(bt_path);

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
  server_request_ = 0;
  active_request_ = 0;

  // isMotionFinished_ = false;
  // isMoveTunePosition_ = false;
  // isContact_ = false;
  // isReset_ = true;
  // initMotion_ = false;
  // intialize tau_cmd to 0
  tau_cmd_.setZero();
  step_length_ = 0.001;
}
void TuningController::update(const ros::Time&, const ros::Duration& period)
{
  // ROS_INFO_STREAM_THROTTLE(0.1, "period " << period);
  // Vector7d tau_cmd;
  // // TODO switch operation
  // if (active_operation_type_ != server_operation_type_)
  // {
  //   // if motion is not finished then wait until it's finished
  //   if (!initMotion_)
  //   {
  //     isReset_ = false;
  //     // if do tuning then reset states
  //     if (server_operation_type_ != 0)
  //     {
  //       isMoveTunePosition_ = false;
  //       isContact_ = false;
  //       // only need to reset when the current motion is not 0
  //       if (active_operation_type_ == 0)
  //         isReset_ = true;
  //     }

  //     active_operation_type_ = server_operation_type_;
  //   }
  // }
  // // TODO specific operations
  // if (active_operation_type_ == 0)
  // {
  //   if (!isReset_)
  //   {
  //     resetOperation();
  //   }
  //   else
  //   {
  //     ROS_DEBUG_ONCE("Move to default position");
  //     moveToDefault();
  //   }
  //   tau_cmd = move_to_pose_motion_->step(period.toSec());
  //   // update motion status
  //   motion_primitive::MotionPrimitiveStatus status =
  //       move_to_pose_motion_->getMotionStatus();
  //   if (status != motion_primitive::MotionPrimitiveStatus::EXECUTING)
  //   {
  //     isMotionFinished_ = true;
  //   }
  // }
  // else if (active_operation_type_ == 1)
  // {
  //   tau_cmd.setZero();
  // }
  // else if (active_operation_type_ == 2)
  // {
  //   tau_cmd.setZero();
  // }
  // else if (active_operation_type_ == 3)
  // {
  //   // fisrt reset motion
  //   if (!isReset_)
  //   {
  //     resetOperation();
  //     tau_cmd = move_to_pose_motion_->step(period.toSec());
  //   }
  //   // move to pretune position and reset force
  //   if (isReset_ && !isMoveTunePosition_)
  //   {
  //     ROS_DEBUG_ONCE("Move to pre-tune position");
  //     moveToPreTunePosition();
  //     tau_cmd = move_to_pose_motion_->step(period.toSec());
  //   }
  //   // move to contact
  //   if (isReset_ && isMoveTunePosition_)
  //   {
  //     moveToContact();
  //     tau_cmd = move_to_contact_motion_->step(period.toSec());
  //   }
  // }

  // update step length
  step_length_ = period.toSec();
  // update controller parameters
  bt_.tickRoot();

  // tau_cmd_.setZero();
  for (size_t i = 0; i < 7; i++)
  {
    joint_handles_[i].setCommand(tau_cmd_(i));
  }
}

void TuningController::tuningParamCallback(
    franka_cartesian_controller::TuningControllerConfig& config, uint32_t level)
{
  // set gain target
  server_kP_linear_ << config.px, config.py, config.pz;
  // set which axis to tune
  server_request_ = config.axis;
  ROS_DEBUG("Receive dynamic reconfigure params");
  ROS_DEBUG_STREAM("kP_linear: " << server_kP_linear_.transpose());
  ROS_DEBUG_STREAM("operation_type: " << server_request_);
}

// void TuningController::resetOperation()
// {
//   // get lock init motion
//   if (!initMotion_)
//   {
//     motion_primitive::MoveToPose motion(controller_);
//     Vector3d eef_pos = controller_->getPositionFeedback();
//     Quaterniond eef_quat = controller_->getOrientationFeedback();
//     Vector3d reset_pos;
//     reset_pos << eef_pos(0), eef_pos(1), eef_pos(2) + 0.05;
//     motion.setParam(eef_pos, eef_quat);
//     move_to_pose_motion_ =
//         std::make_shared<motion_primitive::MoveToPose>(motion);
//     initMotion_ = true;
//   }
//   if (move_to_pose_motion_->isDone())
//   {
//     isReset_ = true;
//     initMotion_ = false;  // release initMotion
//   }
// }

// void TuningController::moveToDefault()
// {
//   if (!initMotion_)
//   {
//     motion_primitive::MoveToPose motion(controller_);
//     motion.setParam(position_default_, quat_default_);
//     move_to_pose_motion_ =
//         std::make_shared<motion_primitive::MoveToPose>(motion);
//     initMotion_ = true;
//   }
//   if (move_to_pose_motion_->isDone())
//   {
//     initMotion_ = false;  // release initMotion
//   }
// }

// void TuningController::moveToPreTunePosition() {}

// void TuningController::moveToContact() {}

NodeStatus TuningController::btSetRequest()
{
  active_request_ = server_request_;
  // ROS_DEBUG_STREAM("[BT] Set active request to " << active_request_);
  return NodeStatus::SUCCESS;
}

NodeStatus TuningController::btIsMotionRunning()
{
  if (move_to_pose_motion_->isDone() && move_to_contact_motion_->isDone())
  {
    // ROS_DEBUG_STREAM(
    //     "[BT] Check condition btIsMotionRunning: No motion running");
    return NodeStatus::FAILURE;
  }
  else
  {
    // ROS_DEBUG_STREAM(
    //     "[BT] Check condition btIsMotionRunning: A motion is running");
    return NodeStatus::SUCCESS;
  }
}

NodeStatus TuningController::btInitializeMoveToPose(TreeNode& self)
{
  auto target_pos = self.getInput<Vector3d>("target_pos");
  auto target_quat = self.getInput<Quaterniond>("target_quat");
  auto linear_speed = self.getInput<double>("linear_speed");
  auto rotation_speed = self.getInput<double>("rotation_speed");
  auto max_time = self.getInput<double>("max_time");

  motion_primitive::MoveToPose motion(controller_);
  motion.setParam(target_pos.value(), target_quat.value(), linear_speed.value(),
                  rotation_speed.value(), max_time.value());
  move_to_pose_motion_ = std::make_shared<motion_primitive::MoveToPose>(motion);
  ROS_DEBUG_STREAM(
      "[BT] btInitializeMoveToPose: initialize moveToPose MP with target pos "
      << target_pos.value().transpose() << ", target quat "
      << target_quat.value().coeffs() << ", linear speed "
      << linear_speed.value() << ", rotation speed " << rotation_speed.value()
      << ", max time " << max_time.value());

  return NodeStatus::SUCCESS;
}

NodeStatus TuningController::btStepMoveToPose()
{
  tau_cmd_ = move_to_pose_motion_->step(step_length_);
  return NodeStatus::SUCCESS;
}

NodeStatus TuningController::btIsDoneMoveToPose()
{
  if (move_to_pose_motion_->isDone())
  {
    // ROS_DEBUG_STREAM("[BT] btIsDoneMoveToPose: MoveToPose motion done");
    return NodeStatus::SUCCESS;
  }
  else
  {
    // ROS_DEBUG_STREAM("[BT] btIsDoneMoveToPose: MoveToPose motion running");
    return NodeStatus::FAILURE;
  }
}

NodeStatus TuningController::btInitializeMoveToContact(TreeNode& self)
{
  auto axis = self.getInput<Vector3d>("axis");
  auto motion_type = self.getInput<std::string>("motion_type");
  auto speed = self.getInput<double>("speed");
  auto force_thresh = self.getInput<double>("force_thresh");
  auto max_time = self.getInput<double>("max_time");
  Vector6d direction, target_force;
  target_force.setZero();
  direction.setZero();
  if (motion_type.value() == "translate")
  {
    direction.head(3) = axis.value();
  }
  else if (motion_type.value() == "rotate")
  {
    direction.tail(3) = axis.value();
  }

  motion_primitive::MoveToContact motion(controller_);
  motion.setParam(direction, target_force, speed.value(), force_thresh.value(),
                  max_time.value());
  move_to_contact_motion_ =
      std::make_shared<motion_primitive::MoveToContact>(motion);
  ROS_DEBUG_STREAM(
      "[BT] btInitializeMoveToContact: initialize moveToContact MP with "
      "direction "
      << direction.transpose() << ", speed " << speed.value()
      << ", force thresh " << force_thresh.value() << ", max time "
      << max_time.value());
  return NodeStatus::SUCCESS;
}

NodeStatus TuningController::btStepMoveToContact()
{
  tau_cmd_ = move_to_contact_motion_->step(step_length_);
  return NodeStatus::SUCCESS;
}

NodeStatus TuningController::btIsDoneMoveToContact()
{
  if (move_to_contact_motion_->isDone())
  {
    // ROS_DEBUG("[BT] btIsDoneMoveToContact: MoveToContact motion done");
    return NodeStatus::SUCCESS;
  }
  else
  {
    // ROS_DEBUG("[BT] btIsDoneMoveToContact: MoveToContact motion running");
    return NodeStatus::FAILURE;
  }
}

NodeStatus TuningController::btNeedReset()
{
  Vector3d eef_pos = controller_->getPositionFeedback();
  if (eef_pos(2) < reset_height_)
  {
    ROS_DEBUG("[BT] btNeedReset: prepare to reset");
    return NodeStatus::SUCCESS;
  }
  else
  {
    return NodeStatus::FAILURE;
  }
}

NodeStatus TuningController::btCheckTuneX()
{
  if (active_request_ == 1)
  {
    // ROS_DEBUG("[BT] btCheckTuneX: tuning X axis");
    return NodeStatus::SUCCESS;
  }
  else
    return NodeStatus::FAILURE;
}

NodeStatus TuningController::btCheckTuneY()
{
  if (active_request_ == 2)
  {
    // ROS_DEBUG("[BT] btCheckTuneY: tuning Y axis");
    return NodeStatus::SUCCESS;
  }
  else
    return NodeStatus::FAILURE;
}

NodeStatus TuningController::btCheckTuneZ()
{
  if (active_request_ == 3)
  {
    // ROS_DEBUG("[BT] btCheckTuneZ: tuning Z axis");
    return NodeStatus::SUCCESS;
  }
  else
    return NodeStatus::FAILURE;
}

NodeStatus TuningController::btCheckDefault()
{
  if (active_request_ == 0)
  {
    // ROS_DEBUG("[BT] btCheckDefault: return to default position");
    return NodeStatus::SUCCESS;
  }
  else
    return NodeStatus::FAILURE;
}
}  // namespace franka_cartesian_controller
PLUGINLIB_EXPORT_CLASS(franka_cartesian_controller::TuningController,
                       controller_interface::ControllerBase)
