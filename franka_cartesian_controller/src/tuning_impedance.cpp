#include <behaviortree_cpp_v3/bt_factory.h>
#include <franka_cartesian_controller/tuning_impedance.h>
#include <pluginlib/class_list_macros.h>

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
bool TuningImpedance::init(hardware_interface::RobotHW* robot_hw,
                           ros::NodeHandle& root_nh,
                           ros::NodeHandle& controller_nh)
{
  // read yaml
  std::string arm_id, control_law;
  std::vector<std::string> joint_names;
  std::vector<double> kP_vec, kP_nullspace_vec, pos_default_vec, pos_pos_x_vec,
      pos_pos_y_vec, pos_neg_x_vec, pos_neg_y_vec, pos_neg_z_vec;
  double gain_ratio;
  bool bt_log;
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
  controller_nh.getParam("bt_path", bt_path_);
  controller_nh.getParam("bt_log", bt_log);
  controller_nh.getParam("reset_height", reset_height_);
  controller_nh.getParam("control_law", control_law);
  // set default dynamics reconfigure
  // https://answers.ros.org/question/28327/dynamic-reconfigure-default-parameters/
  root_nh.setParam("/dynamic_reconfigure_node/px", kP_vec[0]);
  root_nh.setParam("/dynamic_reconfigure_node/py", kP_vec[1]);
  root_nh.setParam("/dynamic_reconfigure_node/pz", kP_vec[2]);
  // control law
  os_controller::ControlLawType control_law_type;
  if (control_law == "pd")
  {
    control_law_type = os_controller::ControlLawType::PD;
  }
  else if (control_law == "force_based")
  {
    control_law_type = os_controller::ControlLawType::FORCE_BASED;
  }
  else if (control_law == "force_based_decouple")
  {
    control_law_type = os_controller::ControlLawType::FORCE_BASED_DECOUPLE;
  }
  else if (control_law == "acceleration_based")
  {
    control_law_type = os_controller::ControlLawType::ACCELERATION_BASED;
  }
  else
  {
    ROS_DEBUG("Unrecognize control law, default to PD control");
    control_law_type = os_controller::ControlLawType::PD;
  }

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
  try
  {
    ft_sensor_handle_ =
        std::make_shared<hardware_interface::ForceTorqueSensorHandle>(
            ft_sensor_interface->getHandle(ft_sensor_name));
  }
  catch (hardware_interface::HardwareInterfaceException& ex)
  {
    ROS_DEBUG_STREAM("error getting state handle: " << ex.what());
  }

  // initialize controller
  ROS_DEBUG_STREAM("intialized controller with kp "
                   << kP.transpose() << " gain_ratio " << gain_ratio
                   << " kp_nullspace " << kP_nullspace.transpose());
  if (hasFtSensor)
  {
    controller_ = std::make_shared<os_controller::OperationalSpaceController>(
        state_handle_, model_handle_, ft_sensor_handle_, kP, gain_ratio,
        kP_nullspace, control_law_type);
  }
  else
  {
    controller_ = std::make_shared<os_controller::OperationalSpaceController>(
        state_handle_, model_handle_, kP, gain_ratio, kP_nullspace,
        control_law_type);
  }
  // motion primitive
  move_to_pose_motion_ =
      std::make_shared<motion_primitive::MoveToPose>(controller_);
  move_to_contact_motion_ =
      std::make_shared<motion_primitive::MoveToContact>(controller_);

  // publisher
  controller_state_publisher_.init(controller_nh, "controller_state", 1);
  pub_rate_ = franka_hw::TriggerRate(500.);

  // dynamic reconfigure
  dynamic_reconfigure_node_ = ros::NodeHandle("dynamic_reconfigure_node");
  dynamic_server_tuning_params_.reset(
      new dynamic_reconfigure::Server<
          franka_cartesian_controller::TuningImpedanceConfig>(
          dynamic_reconfigure_node_));
  dynamic_server_tuning_params_->setCallback(
      std::bind(&TuningImpedance::tuningParamCallback, this,
                std::placeholders::_1, std::placeholders::_2));

  // behavior tree
  // register bt nodes
  factory_.registerNodeType<OneStepDelayNode>("OneStepDelay");
  PortsList setreq_out_ports = {OutputPort<int>("is_status_change_out")};
  factory_.registerSimpleCondition(
      "SetRequest",
      std::bind(&TuningImpedance::btSetRequest, this, std::placeholders::_1),
      setreq_out_ports);
  factory_.registerSimpleCondition(
      "IsMotionRunning", std::bind(&TuningImpedance::btIsMotionRunning, this));
  // move to pose
  PortsList mtp_input_ports = {
      InputPort<Vector3d>("target_pos"), InputPort<Quaterniond>("target_quat"),
      InputPort<double>("linear_speed"), InputPort<double>("rotation_speed"),
      InputPort<double>("max_time")};
  factory_.registerSimpleCondition(
      "InitializeMoveToPose",
      std::bind(&TuningImpedance::btInitializeMoveToPose, this,
                std::placeholders::_1),
      mtp_input_ports);
  factory_.registerSimpleCondition(
      "StepMoveToPose", std::bind(&TuningImpedance::btStepMoveToPose, this));
  factory_.registerSimpleCondition(
      "IsDoneMoveToPose",
      std::bind(&TuningImpedance::btIsDoneMoveToPose, this));
  // move to contact
  PortsList mtc_input_ports = {
      InputPort<Vector3d>("axis"), InputPort<std::string>("motion_type"),
      InputPort<double>("speed"), InputPort<double>("force_thresh"),
      InputPort<double>("max_time")};
  factory_.registerSimpleCondition(
      "InitializeMoveToContact",
      std::bind(&TuningImpedance::btInitializeMoveToContact, this,
                std::placeholders::_1),
      mtc_input_ports);
  factory_.registerSimpleCondition(
      "StepMoveToContact",
      std::bind(&TuningImpedance::btStepMoveToContact, this));
  factory_.registerSimpleCondition(
      "IsDoneMoveToContact",
      std::bind(&TuningImpedance::btIsDoneMoveToContact, this));
  factory_.registerSimpleCondition(
      "NeedReset", std::bind(&TuningImpedance::btNeedReset, this));
  factory_.registerSimpleCondition(
      "CheckTuneX", std::bind(&TuningImpedance::btCheckTuneX, this));
  factory_.registerSimpleCondition(
      "CheckTuneY", std::bind(&TuningImpedance::btCheckTuneY, this));
  factory_.registerSimpleCondition(
      "CheckTuneZ", std::bind(&TuningImpedance::btCheckTuneZ, this));
  factory_.registerSimpleCondition(
      "CheckDefault", std::bind(&TuningImpedance::btCheckDefault, this));
  PortsList checkreq_in_ports = {InputPort<int>("is_status_change_in")};
  factory_.registerSimpleCondition(
      "CheckRequestChange",
      std::bind(&TuningImpedance::btCheckRequestChange, this,
                std::placeholders::_1),
      checkreq_in_ports);
  factory_.registerSimpleCondition(
      "ResetOffsetForce",
      std::bind(&TuningImpedance::btResetOffsetForce, this));
  factory_.registerSimpleCondition(
      "StartErrorLogging",
      std::bind(&TuningImpedance::btStartErrorLogging, this));

  // if (bt_log)
  //   logger_ = std::make_unique<StdCoutLogger>(bt_);
  return true;
}

void TuningImpedance::starting(const ros::Time&)
{
  // start controller
  controller_->start();
  // initialize motion primitive to move to default position
  // motion_primitive::MoveToPose motion(controller_);
  // motion.setParam(position_default_, quat_default_);
  // move_to_pose_motion_ =
  // std::make_shared<motion_primitive::MoveToPose>(motion);

  // set default server params
  // Vector6d controller_gain = controller_->getStiffnessVector();
  // server_kP_linear_ = controller_gain.head(3);
  server_request_ = 0;
  active_request_ = 0;

  // isMotionFinished_ = false;
  // isMoveTunePosition_ = false;
  // isContact_ = false;
  // isReset_ = true;
  // initMotion_ = false;
  // intialize tau_cmd to 0
  elapsed_time_=0;
  tau_cmd_.setZero();
  step_length_ = 0.001;
  bt_ = factory_.createTreeFromFile(bt_path_);
  errorLogging_ = false;
  // initialize error buffer
  pos_error_buffer_ =
      FixedSizeContainer<Vector3d>(buffer_size_, Vector3d::Constant(1e6));
  force_buffer_ =
      FixedSizeContainer<Vector3d>(buffer_size_, Vector3d::Constant(0.));
  ROS_DEBUG_STREAM("Buffer size " << buffer_size_);
}
void TuningImpedance::update(const ros::Time&, const ros::Duration& period)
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
  elapsed_time_+=period.toSec();
  // update controller gain
  Vector6d kp_old = controller_->getStiffnessVector();
  Vector6d kp_new;
  kp_new.head(3) << server_kP_linear_;
  kp_new.tail(3) << kp_old.tail(3);
  // ROS_DEBUG_STREAM_THROTTLE(1., "server_Kp" << std::endl
  //                                           << server_kP_linear_.transpose());
  controller_->setGain(kp_new);

  // update controller parameters
  double time_now = ros::Time::now().toSec();
  bt_.tickRoot();
  // ROS_DEBUG_STREAM_THROTTLE(
  //     1., "tick time " << ros::Time::now().toSec() - time_now);
  // ROS_DEBUG_STREAM_THROTTLE(1., "active request " << active_request_);
  // tau_cmd_.setZero();
  for (size_t i = 0; i < 7; i++)
  {
    joint_handles_[i].setCommand(tau_cmd_(i));
  }

  // logging errors
  if (errorLogging_)
  {
    // get controller error
    Vector6d pos_error = controller_->getPositionControlError();
    pos_error_buffer_.push_back(pos_error.head(3).cwiseAbs());
    Vector6d force = controller_->getForceFeedback();
    force_buffer_.push_back(force.head(3).cwiseAbs());
    // average impedance
    Vector3d avr_pos, avr_force;
    avr_pos.setZero();
    avr_force.setZero();
    for (Vector3d v : pos_error_buffer_.data())
    {
      avr_pos += v;
    }
    avr_pos = avr_pos / buffer_size_;
    for (Vector3d v : force_buffer_.data())
    {
      avr_force += v;
    }
    avr_force = avr_force / buffer_size_;
    ROS_DEBUG_STREAM_THROTTLE(0.5, "Current stiffness estimation (N/m) [Kx, Ky, Kz] = "
                                       << (avr_force.cwiseQuotient(avr_pos)).transpose());
  }

  // publish
  if (pub_rate_())
  {
    if (controller_state_publisher_.trylock())
    {
      auto& msg = controller_state_publisher_.msg_;
      msg.header.stamp = ros::Time::now();
      msg.uptime = elapsed_time_;
      controller_->getPositionFeedback(msg.current.position);
      controller_->getOrientationFeedback(msg.current.quaternion);
      controller_->getEulerAnglesFeedback(msg.current.euler_angles);
      controller_->getVelocityFeedback(msg.current.velocity);
      controller_->getForceFeedback(msg.current.force);
      controller_->getPositionCommand(msg.desired.position);
      controller_->getOrientationCommand(msg.desired.quaternion);
      controller_->getEulerAnglesCommand(msg.desired.euler_angles);
      controller_->getVelocityCommand(msg.desired.velocity);
      // controller_->getForceCommand(msg.desired.force);
      controller_->getPositionControlError(msg.position_control_error);
      // controller_->getInternalForceMeasure(msg.internal_force_data);
      controller_->getJointPosition(msg.joint_position);
      controller_state_publisher_.unlockAndPublish();
    }
  }
}
void TuningImpedance::tuningParamCallback(
    franka_cartesian_controller::TuningImpedanceConfig& config, uint32_t level)
{
  // set gain target
  server_kP_linear_ << config.px, config.py, config.pz;
  // set which axis to tune
  server_request_ = config.axis;
  ROS_DEBUG("Receive dynamic reconfigure params");
  ROS_DEBUG_STREAM("kP_linear: " << server_kP_linear_.transpose());
  ROS_DEBUG_STREAM("operation_type: " << server_request_);
}

// void TuningImpedance::resetOperation()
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

// void TuningImpedance::moveToDefault()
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

// void TuningImpedance::moveToPreTunePosition() {}

// void TuningImpedance::moveToContact() {}

NodeStatus TuningImpedance::btSetRequest(TreeNode& self)
{
  if (active_request_ != server_request_)
  {
    // stop logging error
    errorLogging_ = false;
    self.setOutput("is_status_change_out", 1);
  }
  else
  {
    self.setOutput("is_status_change_out", 0);
  }
  active_request_ = server_request_;
  // ROS_DEBUG_STREAM("[BT] Set active request to " << active_request_);
  return NodeStatus::SUCCESS;
}

NodeStatus TuningImpedance::btIsMotionRunning()
{
  if (move_to_pose_motion_->isDone() && move_to_contact_motion_->isDone())
  {
    // ROS_DEBUG_STREAM(
    //     "[BT] Check condition btIsMotionRunning: No motion running");
    // ROS_DEBUG_THROTTLE(1., "ismotionrunning false");

    return NodeStatus::FAILURE;
  }
  else
  {
    // ROS_DEBUG_THROTTLE(1., "ismotionrunning true");
    // ROS_DEBUG_STREAM(
    //     "[BT] Check condition btIsMotionRunning: A motion is running");
    return NodeStatus::SUCCESS;
  }
}

NodeStatus TuningImpedance::btInitializeMoveToPose(TreeNode& self)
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
      "[BT] btInitializeMoveToPose: initialize moveToPose MP with target "
      "pos "
      << target_pos.value().transpose() << ", target quat "
      << target_quat.value().coeffs() << ", linear speed "
      << linear_speed.value() << ", rotation speed " << rotation_speed.value()
      << ", max time " << max_time.value());

  return NodeStatus::SUCCESS;
}

NodeStatus TuningImpedance::btStepMoveToPose()
{
  tau_cmd_ = move_to_pose_motion_->step(step_length_);
  return NodeStatus::SUCCESS;
}

NodeStatus TuningImpedance::btIsDoneMoveToPose()
{
  if (move_to_pose_motion_->isDone())
  {
    // ROS_DEBUG_STREAM("[BT] btIsDoneMoveToPose: MoveToPose motion done");
    return NodeStatus::SUCCESS;
  }
  else
  {
    // ROS_DEBUG_STREAM("[BT] btIsDoneMoveToPose: MoveToPose motion
    // running");
    return NodeStatus::FAILURE;
  }
}

NodeStatus TuningImpedance::btInitializeMoveToContact(TreeNode& self)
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

NodeStatus TuningImpedance::btStepMoveToContact()
{
  tau_cmd_ = move_to_contact_motion_->step(step_length_);
  return NodeStatus::SUCCESS;
}

NodeStatus TuningImpedance::btIsDoneMoveToContact()
{
  if (move_to_contact_motion_->isDone())
  {
    // ROS_DEBUG("[BT] btIsDoneMoveToContact: MoveToContact motion done");
    return NodeStatus::SUCCESS;
  }
  else
  {
    // ROS_DEBUG("[BT] btIsDoneMoveToContact: MoveToContact motion
    // running");
    return NodeStatus::FAILURE;
  }
}

NodeStatus TuningImpedance::btNeedReset()
{
  Vector3d eef_pos = controller_->getPositionFeedback();
  // ROS_DEBUG_STREAM_THROTTLE(0.5, "eef_pos " << eef_pos.transpose());
  // ROS_DEBUG_STREAM_THROTTLE(0.5, "reset_height " << reset_height_);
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

NodeStatus TuningImpedance::btCheckTuneX()
{
  if (active_request_ == 1)
  {
    // ROS_DEBUG("[BT] btCheckTuneX: tuning X axis");
    return NodeStatus::SUCCESS;
  }
  else
    return NodeStatus::FAILURE;
}

NodeStatus TuningImpedance::btCheckTuneY()
{
  if (active_request_ == 2)
  {
    // ROS_DEBUG("[BT] btCheckTuneY: tuning Y axis");
    return NodeStatus::SUCCESS;
  }
  else
    return NodeStatus::FAILURE;
}

NodeStatus TuningImpedance::btCheckTuneZ()
{
  if (active_request_ == 3)
  {
    // ROS_DEBUG("[BT] btCheckTuneZ: tuning Z axis");
    return NodeStatus::SUCCESS;
  }
  else
    return NodeStatus::FAILURE;
}

NodeStatus TuningImpedance::btCheckDefault()
{
  if (active_request_ == 0)
  {
    // ROS_DEBUG("[BT] btCheckDefault: return to default position");
    return NodeStatus::SUCCESS;
  }
  else
    return NodeStatus::FAILURE;
}

NodeStatus TuningImpedance::btCheckRequestChange(TreeNode& self)
{
  auto is_status_change = self.getInput<int>("is_status_change_in");
  if (is_status_change.value() == 1)
  {
    // NOTE need to reset the whole tree in order to reset the Tune tree
    // (SequenceStar)
    bt_.haltTree();
    return NodeStatus::SUCCESS;
  }
  else
  {
    return NodeStatus::FAILURE;
  }
}
NodeStatus TuningImpedance::btResetOffsetForce()
{
  controller_->resetOffsetForce();
  ROS_DEBUG("[BT] btResetOffsetForce: controller reset offset force");
  return NodeStatus::SUCCESS;
}

NodeStatus TuningImpedance::btStartErrorLogging()
{
  errorLogging_ = true;
  ROS_DEBUG("[BT] btResetOffsetForce: start logging error");
  return NodeStatus::SUCCESS;
}

}  // namespace franka_cartesian_controller
PLUGINLIB_EXPORT_CLASS(franka_cartesian_controller::TuningImpedance,
                       controller_interface::ControllerBase)
