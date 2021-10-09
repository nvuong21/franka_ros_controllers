#include <franka_cartesian_controller/gain_tuner.h>
#include <pluginlib/class_list_macros.h>

namespace franka_cartesian_controller
{
bool GainTuner::init(hardware_interface::RobotHW* robot_hw,
                     ros::NodeHandle& root_nh, ros::NodeHandle& controller_nh)
{
  std::string arm_id, control_law;
  std::vector<std::string> joint_names;
  std::vector<double> kP_vec, kP_nullspace_vec, posA, posB, quatA, quatB;
  double gain_ratio, publish_rate;
  bool useDynamicReconfigure;
  controller_nh.getParam("arm_id", arm_id);
  controller_nh.getParam("joint_names", joint_names);
  controller_nh.getParam("gain/P", kP_vec);
  controller_nh.getParam("gain/ratio", gain_ratio);
  controller_nh.getParam("gain/P_nullspace", kP_nullspace_vec);
  controller_nh.getParam("speed_factor", speed_factor_);
  controller_nh.getParam("motion", motion_type_);
  controller_nh.getParam("plane", motion_plane_);
  controller_nh.getParam("posA", posA);
  controller_nh.getParam("posB", posB);
  controller_nh.getParam("quatA", quatA);
  controller_nh.getParam("quatB", quatB);
  controller_nh.getParam("publish_rate", publish_rate);
  controller_nh.getParam("control_law", control_law);
  controller_nh.getParam("use_dynamic_reconfigure", useDynamicReconfigure);

  ROS_DEBUG_STREAM("motion type " << motion_type_);

  publish_rate_ = franka_hw::TriggerRate(publish_rate);
  posA_ = Vector3d::Map(posA.data());
  posB_ = Vector3d::Map(posB.data());
  quatA_.coeffs() << quatA[1], quatA[2], quatA[3], quatA[0];
  quatB_.coeffs() << quatB[1], quatB[2], quatB[3], quatB[0];

  // default gain
  Vector6d kP = Vector6d::Map(kP_vec.data());
  Vector7d kP_nullspace = Vector7d::Map(kP_nullspace_vec.data());
  server_kp_ = kP;
  server_dr_ = Vector6d::Constant(gain_ratio);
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

  controller_ = std::make_shared<os_controller::OperationalSpaceController>(
      state_handle_, model_handle_, kP, gain_ratio, kP_nullspace,
      control_law_type);
  move_to_pose_motion_ =
      std::make_shared<motion_primitive::MoveToPose>(controller_);
  // publisher
  controller_state_publisher_.init(controller_nh, "controller_state", 1);
  mp_status_publisher_.init(controller_nh, "mp_status", 1);

  if (useDynamicReconfigure)
  {
    dynamic_reconfigure_node_ = ros::NodeHandle("dynamic_reconfigure_node");
    dynamic_server_tuning_params_.reset(
        new dynamic_reconfigure::Server<
            franka_cartesian_controller::TuningGainConfig>(
            dynamic_reconfigure_node_));
    dynamic_server_tuning_params_->setCallback(
        std::bind(&GainTuner::tuningParamCallback, this, std::placeholders::_1,
                  std::placeholders::_2));
  }
}

void GainTuner::starting(const ros::Time&)
{
  controller_->start();
  controller_->updateState();
  motion_primitive::MoveToPose motion(controller_);
  if (motion_type_ == "sin")
  {
    Vector3d eef_pos = controller_->getPositionFeedback();
    Quaterniond eef_quat = controller_->getOrientationFeedback();
    motion.setParam(eef_pos, eef_quat);
    // set reference
    quat_reference_ = eef_quat;
    pos_reference_ = eef_pos;
    // if (motion_plane_ == "xy")
    //   pos_reference_ = eef_pos(2);
    // else if (motion_plane_ == "xz")
    //   pos_reference_ = eef_pos(1);
    // else if (motion_plane_ == "yz")
    //   pos_reference_ = eef_pos(0);
  }
  else if (motion_type_ == "linear")
  {
    motion.setParam(posA_, quatA_, speed_factor_, 5);
    isWaypointA = false;
  }
  move_to_pose_motion_ = std::make_shared<motion_primitive::MoveToPose>(motion);
  ROS_DEBUG_STREAM("move_to_pose done " << move_to_pose_motion_->isDone());
  elapsed_time_ = 0;
  delay_steps_ = 1000;
  pos_error_buffer_ =
      FixedSizeContainer<Vector3d>((int)(T_ / 1e-3), Vector3d::Constant(0));
}

void GainTuner::update(const ros::Time& now, const ros::Duration& period)
{
  elapsed_time_ += period.toSec();
  // set gain
  // controller_->setGain(server_kp_, server_dr_);
  Vector7d tau_cmd;
  tau_cmd.setZero();
  if (motion_type_ == "linear")
  {
    // check motion done
    if (move_to_pose_motion_->isDone())
    {
      delay_steps_ -= 1;
      if (delay_steps_ <= 0)
      {
        delay_steps_ = 1000;
        toggleBool(isWaypointA);
        motion_primitive::MoveToPose motion(controller_, server_kp_,
                                            server_dr_);
        if (isWaypointA)
          motion.setParam(posA_, quatA_, speed_factor_, 5);
        else
          motion.setParam(posB_, quatB_, speed_factor_, 5);
        move_to_pose_motion_ =
            std::make_shared<motion_primitive::MoveToPose>(motion);
      }
    }
    tau_cmd = move_to_pose_motion_->step(period.toSec());
  }
  else if (motion_type_ == "sin")
  {
    double a = 0.05;
    // double T = 5;  // period of 1 cycle
    double x = a * std::sin(2 * M_PI / T_ * elapsed_time_);
    double y = 0.5 * a * std::sin(4 * M_PI / T_ * elapsed_time_);
    double vx = a * 2 * M_PI / T_ * std::cos(2 * M_PI / T_ * elapsed_time_);
    double vy = a * 2 * M_PI / T_ * std::cos(4 * M_PI / T_ * elapsed_time_);
    Vector3d delta_pd, pd;
    Vector6d vd;
    vd.setZero();
    if (motion_plane_ == "xy")
    {
      delta_pd << x, y, 0;
      vd.head(2) << vx, vy;
    }
    else if (motion_plane_ == "xz")
    {
      delta_pd << x, 0, y;
      vd(0) = vx;
      vd(2) = vy;
    }
    else if (motion_plane_ == "yz")
    {
      delta_pd << 0, x, y;
      vd(1) = vx;
      vd(2) = vy;
    }
    pd << pos_reference_ + delta_pd;
    controller_->updateState();
    tau_cmd = controller_->forward(pd, quat_reference_, vd);
    // pos_error_buffer_
    Vector6d pos_error = controller_->getPositionControlError();
    pos_error_buffer_.push_back(pos_error.head(3).cwiseAbs() * 1000);
    Vector3d avr_pos_error;
    for (Vector3d v : pos_error_buffer_.data())
    {
      avr_pos_error += v;
    }
    avr_pos_error << avr_pos_error / (T_ / 1e-3);
    ROS_DEBUG_STREAM_THROTTLE(
        T_, "average error (mm) [x, y, z] = " << avr_pos_error.transpose());
  }

  for (size_t i = 0; i < 7; i++)
  {
    joint_handles_[i].setCommand(tau_cmd(i));
  }
  publish(elapsed_time_);
}

void GainTuner::tuningParamCallback(
    franka_cartesian_controller::TuningGainConfig& config, uint32_t level)
{
  server_kp_ << config.px, config.py, config.pz, config.prx, config.pry,
      config.prz;
  server_dr_ << config.dx, config.dy, config.dz, config.drx, config.dry,
      config.drz;
  ROS_DEBUG("Receive dynamic reconfigure params");
  ROS_DEBUG_STREAM("kp: " << server_kp_.transpose());
  ROS_DEBUG_STREAM("dr: " << server_dr_.transpose());
}

void GainTuner::publish(const double& now)
{
  if (publish_rate_())
  {
    if (controller_state_publisher_.trylock())
    {
      auto& msg = controller_state_publisher_.msg_;
      msg.header.stamp = ros::Time::now();
      msg.uptime = now;
      controller_->getPositionFeedback(msg.current.position);
      controller_->getOrientationFeedback(msg.current.quaternion);
      controller_->getEulerAnglesFeedback(msg.current.euler_angles);
      controller_->getVelocityFeedback(msg.current.velocity);
      // controller_->getForceFeedback(msg.current.force);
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
    if (mp_status_publisher_.trylock())
    {
      auto& msg = mp_status_publisher_.msg_;
      msg.header.stamp = ros::Time::now();
      // msg.uptime = time_data_.readFromNonRT()->uptime.toSec();
      // msg.type = curr_motion_ptr_->getType();
      msg.status = move_to_pose_motion_->getMotionStatus();
      // msg.description = curr_motion_ptr_->getDescription();
      mp_status_publisher_.unlockAndPublish();
    }
  }
}

}  // namespace franka_cartesian_controller

PLUGINLIB_EXPORT_CLASS(franka_cartesian_controller::GainTuner,
                       controller_interface::ControllerBase)
