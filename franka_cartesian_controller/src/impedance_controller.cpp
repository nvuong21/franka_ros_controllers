#include <franka_cartesian_controller/impedance_controller.h>
#include <franka_cartesian_controller/pseudo_inversion.h>
#include <pluginlib/class_list_macros.h>



Vector7d ImpedanceController::forward(const Vector3d& pd,
                                             const Quaterniond& qd,
                                             const Vector6d& vd,
                                             const Vector6d& fd, 
                                             const Vector3d& u_rl)
{
  Vector7d tau_cmd;
  if (!isRunning)
  {
    tau_cmd = Vector7d::Zero();
  }
  else
  {

    // ROS_DEBUG_STREAM_THROTTLE(0.01, "Kp" << std::endl<< Kp_);
    // ROS_DEBUG_STREAM_THROTTLE(0.01, "Kd" << std::endl<<Kd_);
    Vector3d u_rl_ = u_rl  
    desired_.position = pd;
    desired_.quaternion = qd;
    desired_.euler_angles = qd.toRotationMatrix().eulerAngles(0, 1, 2);
    for (size_t i = 0; i < 3; i++)
    {
      // if (i != 1)
      // {
      //   if (desired_.euler_angles(i) >M_PI)
      //   {
      //     desired_.euler_angles(i) -= M_PI;
      //   }
      //   else if (desired_.euler_angles(i) > M_PI)
      //   {
      //     desired_.euler_angles(i) -= 2 * M_PI;
      //   }
      // }
      // else
      // {
      // }
      if (desired_.euler_angles(i) <= -M_PI / 2)
      {
        desired_.euler_angles(i) += M_PI;
      }
      else if (desired_.euler_angles(i) > M_PI / 2)
      {
        desired_.euler_angles(i) -= M_PI;
      }
    }

    desired_.velocity = vd;
    desired_.force = fd;

    // position error
    error_.head(3) = desired_.position - current_.position;
    // orientation error
    error_.tail(3) = transformation::quaternionDifference(current_.quaternion,
                                                          desired_.quaternion);
    error_dot_ = desired_.velocity - current_.velocity;

    // position control
    Vector3d u_pos = Kp_.topLeftCorner(3, 3) * error_.head(3) +
                      Kd_.topLeftCorner(3, 3) * error_dot_.head(3);
    Vector3d u_rot = Kp_.bottomRightCorner(3, 3) * error_.tail(3) +
                      Kd_.bottomRightCorner(3, 3) * error_dot_.tail(3);

    // force controler
    Vector6d u_force = Kf_ * desired_.force;

    Eigen::MatrixXd jacobian_pinv_;
    pseudoInverse(jacobian_, jacobian_pinv_, true);
    
    tau_cmd = mass_matrix_ * (jacobian_pinv_.leftCols(3) * (u_pos + u_rl_) + 
              jacobian_.rightCols(3) * u_rot +
              jacobian_pinv_ * u_force + coriolis_);



    // Vector6d u_position = inertia_ee_ * S_ * (Kp_ * error_ + Kd_ *
    // error_dot_);
    // ---- DECOUPLE VER 1
    // Vector3d u_pos = inertia_ee_pos_ * S_.topLeftCorner(3, 3) *
    //                  (Kp_.topLeftCorner(3, 3) * error_.head(3) +
    //                   Kd_.topLeftCorner(3, 3) * error_dot_.head(3));
    // Vector3d u_rot = inertia_ee_rot_ * S_.bottomRightCorner(3, 3) *
    //                  (Kp_.bottomRightCorner(3, 3) * error_.tail(3) +
    //                   Kd_.bottomRightCorner(3, 3) * error_dot_.tail(3));

    // // ---- DECOUPLE VER 2
    // Vector3d u_pos = inertia_ee_.topLeftCorner(3, 3) * S_.topLeftCorner(3, 3) *
    //                  (Kp_.topLeftCorner(3, 3) * error_.head(3) +
    //                   Kd_.topLeftCorner(3, 3) * error_dot_.head(3));
    // Vector3d u_rot = inertia_ee_.bottomRightCorner(3, 3) *
    //                  S_.bottomRightCorner(3, 3) *
    //                  (Kp_.bottomRightCorner(3, 3) * error_.tail(3) +
    //                   Kd_.bottomRightCorner(3, 3) * error_dot_.tail(3));

    // ROS_DEBUG_STREAM_THROTTLE(
    //     1, "scaled gain"
    //            << std::endl
    //            << inertia_ee_ * Kp_);

    // ROS_DEBUG_STREAM_THROTTLE(
    //     1, "inertia matrix"
    //            << std::endl
    //            << inertia_ee_);

    // ROS_DEBUG_STREAM_THROTTLE(
    //     1, "scaled gain pos"
    //            << std::endl
    //            << inertia_ee_.topLeftCorner(3, 3) * Kp_.topLeftCorner(3, 3));
    // ROS_DEBUG_STREAM_THROTTLE(1, "scaled gain orientation"
    //                                  << std::endl
    //                                  << inertia_ee_.bottomRightCorner(3, 3) *
    //                                         Kp_.bottomRightCorner(3, 3));

    // ROS_DEBUG_STREAM_THROTTLE(1, "jacobian" << std::endl << jacobian_);
    // ROS_DEBUG_STREAM_THROTTLE(1, "mass matrix" << std::endl << mass_matrix_);


    // nullspace torque
    // ------------------------ TODO: Nullspace ------------------------------------------
    // Matrix7d nullspace_matrix =
    //     mass_matrix_ * (IDENTITY_7X7 - jacobian_pinv_ * jacobian_);
    // // Matrix7d nullspace_matrix = IDENTITY_7X7 - jacobian_pinv_ * jacobian_;
    // Vector7d tau_null = Kp_nullspace_ * (theta_reference_ - theta_) -
    //                     Kd_nullspace_ * dq_filter_;

    // tau_cmd = jacobian_.transpose() * (u_position + u_force) + coriolis_ +
    //           nullspace_matrix * tau_null;
    // tau_cmd = jacobian_.topRows(3).transpose() * u_pos +
    //           jacobian_.bottomRows(3).transpose() * u_rot +
    //           jacobian_.transpose() * u_force + coriolis_ +
    //           nullspace_matrix * tau_null;




    // saturate torque
    saturateTorqueRate(tau_cmd, prev_tau_cmd_, dtau_max_);
  }
  return tau_cmd;
}

void ImpedanceController::start()
{
  franka::RobotState robot_state = state_handle_->getRobotState();
  // reset state
  if (useForceTorqueSensor)
  {
    // reference frame
    Eigen::Affine3d F_T_S;
    F_T_S.translation() = force_torque_sensor::FLANGE_P_SENSOR;
    F_T_S.linear() = force_torque_sensor::FLANGE_Q_SENSOR.toRotationMatrix();
    Eigen::Affine3d F_T_EE(Eigen::Matrix4d::Map(robot_state.F_T_EE.data()));
    Eigen::Affine3d EE_T_S = F_T_EE.inverse() * F_T_S;
    EE_p_S_ = EE_T_S.translation();
    EE_q_S_ = EE_T_S.linear();
    ROS_DEBUG_STREAM("EE_p_S_" << std::endl << EE_p_S_);
    ROS_DEBUG_STREAM("EE_q_S_" << std::endl << EE_q_S_.coeffs());

    Eigen::Affine3d Tee(Eigen::Matrix4d::Map(robot_state.O_T_EE.data()));
    Quaterniond q;
    q = Tee.linear();
    f_offset_ = transformation::transformSpatial(readFtSensor(), q);
    desired_.setToCurrent(robot_state, f_offset_);
    current_.setToCurrent(robot_state, f_offset_);
    // force reading internal
    Vector6d fK = Vector6d::Map(robot_state.K_F_ext_hat_K.data());
    f_offset_rs_ = transformation::transformSpatial(fK, q);
    f_rs_ = f_offset_rs_;
    // f_offset_rs_ = fK;
    // f_rs_ = fK;
  }
  else
  {
    desired_.setToCurrent(robot_state);
    current_.setToCurrent(robot_state);
    Vector6d fK = Vector6d::Map(robot_state.K_F_ext_hat_K.data());
    f_offset_ = transformation::transformSpatial(fK, current_.quaternion);
  }


  // reset compliant frame

  dq_filter_.setZero();
  isRunning = true;
  // reference for nullspace
  theta_reference_ = Vector7d::Map(robot_state.q.data());
}

void ImpedanceController::updateState()
{
  franka::RobotState robot_state = state_handle_->getRobotState();
  theta_ = Vector7d::Map(robot_state.q.data());
  Eigen::Affine3d Tee(Eigen::Matrix4d::Map(robot_state.O_T_EE.data()));
  current_.position = Tee.translation();
  current_.quaternion = Tee.linear();
  current_.euler_angles = Tee.linear().eulerAngles(0, 1, 2);
  for (size_t i = 0; i < 3; i++)
  {
    // if (i != 1)
    // {
    //   if (current_.euler_angles(i) <= -M_PI)
    //   {
    //     current_.euler_angles(i) += 2 * M_PI;
    //   }
    //   else if (current_.euler_angles(i) > M_PI)
    //   {
    //     current_.euler_angles(i) -= 2 * M_PI;
    //   }
    // }
    // else
    // {
    // }
    if (current_.euler_angles(i) <= -M_PI / 2)
    {
      current_.euler_angles(i) += M_PI;
    }
    else if (current_.euler_angles(i) > M_PI / 2)
    {
      current_.euler_angles(i) -= M_PI;
    }
  }
  // update filter state
  Vector7d dq(Vector7d::Map(robot_state.dq.data()));
  dq_filter_ = (1 - alpha_) * dq_filter_ + alpha_ * dq;
  Vector6d force;
  if (useForceTorqueSensor)
  {
    force =
        transformation::transformSpatial(readFtSensor(), current_.quaternion);
    // ROS_DEBUG_STREAM_THROTTLE(1., "force "<<std::endl << force);
    Vector6d fK(Vector6d::Map(robot_state.K_F_ext_hat_K.data()));
    Vector6d current_force_rs =
        transformation::transformSpatial(fK, current_.quaternion);
    f_rs_ = (1 - alpha_) * f_rs_ + alpha_ * current_force_rs;
    // f_rs_ = (1 - alpha_) * f_rs_ + alpha_ * fK;
  }
  else
  {
    Vector6d fK = Vector6d::Map(robot_state.K_F_ext_hat_K.data());
    force = transformation::transformSpatial(fK, current_.quaternion);
  }
  current_.force = (1 - alpha_) * current_.force + alpha_ * force;

  std::array<double, 42> jacobian_array =
      model_handle_->getZeroJacobian(franka::Frame::kEndEffector);
  jacobian_ = Eigen::Matrix<double, 6, 7>::Map(jacobian_array.data());
  current_.velocity = jacobian_ * dq_filter_;

  std::array<double, 7> coriolis_array = model_handle_->getCoriolis();
  Eigen::Map<Vector7d> coriolis(coriolis_array.data());

  std::array<double, 49> mass_array = model_handle_->getMass();
  mass_matrix_ = Matrix7d::Map(mass_array.data());
  // calculate end-effector inertia
  // Matrix7d Minv = mass_matrix_.inverse();
  // Matrix3d inertia_ee_pos_inverse, inertia_ee_rot_inverse;
  // Matrix6d inertia_ee_inverse;
  // inertia_ee_pos_inverse =
  //     jacobian_.topRows(3) * Minv * jacobian_.topRows(3).transpose();
  // inertia_ee_rot_inverse =
  //     jacobian_.bottomRows(3) * Minv * jacobian_.bottomRows(3).transpose();
  // inertia_ee_inverse = jacobian_ * Minv * jacobian_.transpose();
  // inertia_ee_ = inertia_ee_inverse.inverse();
  // inertia_ee_pos_ = inertia_ee_pos_inverse.inverse();
  // inertia_ee_rot_ = inertia_ee_rot_inverse.inverse();
  prev_tau_cmd_ = Vector7d::Map(robot_state.tau_J_d.data());
}




bool ImpedanceController::init(hardware_interface::RobotHW* robot_hw,
                           ros::NodeHandle& root_nh,
                           ros::NodeHandle& controller_nh, 
                           ros::NodeHandle& controller_subscriber_nh)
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
  Vector6d kp, kd, kf;
  if (!controller_nh.getParam("gain/kp", kp))
  {
    ROS_ERROR("Could not read kp");
    return false;
  }
  if (!controller_nh.getParam("gain/kd", kd))
  {
    ROS_ERROR("Could not read kd");
    return false;
  }
  if (!controller_nh.getParam("gain/kf", kf))
  {
    ROS_ERROR("Could not read kf");
    return false;
  }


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


  // state publisher
  controller_state_publisher_.init(controller_nh, "controller_state", 1);
  eef_task_publisher_.init(controller_nh, "eef_state_task", 1);
  mp_status_publisher_.init(controller_nh, "mp_status", 1);
  // subscriber
  sub_command_ = controller_subscriber_nh.subscribe<std_msgs::Float64MultiArray>(
      "policy_command", 1, &ImpedanceController::commandCB, this);


  return true;
}

void MotionGenerator::starting()
{
  // initialize controller
  controller_->start();
}





void MotionGenerator::update()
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





PLUGINLIB_EXPORT_CLASS(franka_cartesian_controller::ImpedanceController,
                       controller_interface::ControllerBase)
