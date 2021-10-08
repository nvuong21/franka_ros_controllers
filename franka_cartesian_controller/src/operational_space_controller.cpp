#include <franka_cartesian_controller/operational_space_controller.h>

namespace os_controller
{
EndEffectorState::EndEffectorState()
{
  position.setZero();
  quaternion.setIdentity();
  euler_angles.setZero();
  velocity.setZero();
  force.setZero();
}

void EndEffectorState::setToCurrent(const franka::RobotState& robot_state)
{
  Eigen::Affine3d Tee(Eigen::Matrix4d::Map(robot_state.O_T_EE.data()));
  position = Tee.translation();
  quaternion = Tee.linear();
  euler_angles = Tee.linear().eulerAngles(0, 1, 2);
  velocity.setZero();
  Vector6d fK = Vector6d::Map(robot_state.K_F_ext_hat_K.data());
  force = transformation::transformSpatial(fK, quaternion);
}

void EndEffectorState::setToCurrent(const franka::RobotState& robot_state,
                                    const Vector6d& f)
{
  Eigen::Affine3d Tee(Eigen::Matrix4d::Map(robot_state.O_T_EE.data()));
  position = Tee.translation();
  quaternion = Tee.linear();
  euler_angles = Tee.linear().eulerAngles(0, 1, 2);
  velocity.setZero();
  force = f;
}

OperationalSpaceController::OperationalSpaceController(
    std::shared_ptr<franka_hw::FrankaStateHandle> state_handle,
    std::shared_ptr<franka_hw::FrankaModelHandle> model_handle, Vector6d kp,
    double damping_ratio, Vector7d kp_nullspace, int control_law_type)
{
  // copy ptr
  state_handle_ = state_handle;
  model_handle_ = model_handle;
  // set gain
  kp_vector_default_ = kp;
  damping_ratio_default_ = damping_ratio;
  Kp_nullspace_ = Eigen::DiagonalMatrix<double, 7>(kp_nullspace);
  Kd_nullspace_ = Kp_nullspace_.cwiseSqrt();

  desired_ = EndEffectorState();
  current_ = EndEffectorState();
  S_.setIdentity();
  f_offset_.setZero();
  pc_.setZero();
  qc_.setIdentity();
  Kp_.setIdentity();
  Kd_.setZero();
  damping_ratio_ = damping_ratio;
  Kp_target_.setIdentity();
  Kd_target_.setZero();
  dq_filter_.setZero();
  jacobian_.setZero();
  // inertia_ee_.setZero();
  coriolis_.setZero();
  prev_tau_cmd_.setZero();
  isRunning = false;
  useForceTorqueSensor = false;
  ft_sensor_handle_ = nullptr;
  f_rs_.setZero();
  f_offset_rs_.setZero();
  // default control law to Khatib
  control_law_type_ = (ControlLawType)control_law_type;
}

OperationalSpaceController::OperationalSpaceController(
    std::shared_ptr<franka_hw::FrankaStateHandle> state_handle,
    std::shared_ptr<franka_hw::FrankaModelHandle> model_handle,
    std::shared_ptr<hardware_interface::ForceTorqueSensorHandle>
        ft_sensor_handle,
    Vector6d kp, double damping_ratio, Vector7d kp_nullspace,
    int control_law_type)
    : OperationalSpaceController(state_handle, model_handle, kp, damping_ratio,
                                 kp_nullspace, control_law_type)
{
  ft_sensor_handle_ = ft_sensor_handle;
  useForceTorqueSensor = true;
}

Vector7d OperationalSpaceController::forward(const Vector3d& pd,
                                             const Quaterniond& qd,
                                             const Vector6d& vd,
                                             const Vector6d& fd,
                                             const Matrix6d& Sd)
{
  Vector7d tau_cmd;
  if (!isRunning)
  {
    tau_cmd = Vector7d::Zero();
  }
  else
  {
    // update gain
    Kp_ = EMAFilter<Matrix6d>(Kp_, Kp_target_, alpha_);
    Kd_ = EMAFilter<Matrix6d>(Kd_, Kd_target_, alpha_);
    // ROS_DEBUG_STREAM_THROTTLE(1., "Kp" << std::endl << Kp_);
    // ROS_DEBUG_STREAM_THROTTLE(1., "Kd" << std::endl << Kd_);

    // update desired state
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
    S_ = Sd;
    // update compliant frame
    pc_ = S_.topLeftCorner(3, 3) * pd +
          (IDENTITY_3X3 - S_.topLeftCorner(3, 3)) * current_.position;
    qc_ = desired_.quaternion;

    // position error
    error_.head(3) = desired_.position - current_.position;
    // orientation error
    error_.tail(3) = transformation::quaternionDifference(current_.quaternion,
                                                          desired_.quaternion);
    error_dot_ = desired_.velocity - current_.velocity;

    // position control
    if (control_law_type_ == ControlLawType::PD)
    {
      tau_cmd = pdControl();
    }
    else if (control_law_type_ == ControlLawType::FORCE_BASED)
    {
      tau_cmd = forceBased();
    }
    else if (control_law_type_ == ControlLawType::FORCE_BASED_DECOUPLE)
    {
      tau_cmd = forceBasedDecouple();
    }
    else if (control_law_type_ == ControlLawType::ACCELERATION_BASED)
    {
      tau_cmd = accelerationBased();
    }
    // force control
    tau_cmd << tau_cmd +
                   jacobian_.transpose() * (IDENTITY_6X6 - S_) *
                       desired_.force +
                   coriolis_;

    // saturate torque
    saturateTorqueRate(tau_cmd, prev_tau_cmd_, dtau_max_);
  }
  return tau_cmd;
}

void OperationalSpaceController::start()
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
  S_.setIdentity();
  // set gain to default
  setGain(kp_vector_default_, damping_ratio_default_);
  Kp_ = Kp_target_;
  Kd_ = Kd_target_;
  // reset compliant frame
  pc_ = desired_.position;
  qc_ = desired_.quaternion;
  dq_filter_.setZero();
  isRunning = true;
  // reference for nullspace
  theta_reference_ = Vector7d::Map(robot_state.q.data());
}

void OperationalSpaceController::updateState()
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
  // dq_filter_ = (1 - alpha_) * dq_filter_ + alpha_ * dq;
  dq_filter_ = dq;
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
    // ROS_DEBUG_STREAM_THROTTLE(0.5, "fk " << fK.transpose());
    force = transformation::transformSpatial(fK, current_.quaternion);
  }
  current_.force = (1 - alpha_) * current_.force + alpha_ * force;

  std::array<double, 42> jacobian_array =
      model_handle_->getZeroJacobian(franka::Frame::kEndEffector);
  jacobian_ = Eigen::Matrix<double, 6, 7>::Map(jacobian_array.data());
  current_.velocity = jacobian_ * dq_filter_;

  std::array<double, 7> coriolis_array = model_handle_->getCoriolis();
  Eigen::Map<Vector7d> coriolis_(coriolis_array.data());

  std::array<double, 49> mass_array = model_handle_->getMass();
  mass_matrix_ = Matrix7d::Map(mass_array.data());
  // calculate end-effector inertia
  Matrix7d Minv = mass_matrix_.inverse();
  Matrix3d inertia_ee_pos_inverse, inertia_ee_rot_inverse;
  Matrix6d inertia_ee_inverse;
  inertia_ee_pos_inverse =
      jacobian_.topRows(3) * Minv * jacobian_.topRows(3).transpose();
  inertia_ee_rot_inverse =
      jacobian_.bottomRows(3) * Minv * jacobian_.bottomRows(3).transpose();
  inertia_ee_inverse = jacobian_ * Minv * jacobian_.transpose();
  inertia_ee_ = inertia_ee_inverse.inverse();
  inertia_ee_pos_ = inertia_ee_pos_inverse.inverse();
  inertia_ee_rot_ = inertia_ee_rot_inverse.inverse();
  prev_tau_cmd_ = Vector7d::Map(robot_state.tau_J_d.data());
  if (control_law_type_ == ControlLawType::ACCELERATION_BASED)
  {
    jacobian_pinv_ = pseudoInverse(jacobian_);
  }
  else if (control_law_type_ == ControlLawType::FORCE_BASED or
           control_law_type_ == ControlLawType::FORCE_BASED_DECOUPLE)
  {
    jacobian_pinv_ = Minv * jacobian_.transpose() * inertia_ee_;
  }
}

Vector7d OperationalSpaceController::updateAndForward(const Vector3d& pd,
                                                      const Quaterniond& qd,
                                                      const Vector6d& vd,
                                                      const Vector6d& fd,
                                                      const Matrix6d& Sd)
{
  updateState();
  return forward(pd, qd, vd, fd, Sd);
}

void OperationalSpaceController::resetOffsetForce()
{
  franka::RobotState robot_state = state_handle_->getRobotState();
  Eigen::Affine3d Tee(Eigen::Matrix4d::Map(robot_state.O_T_EE.data()));
  Quaterniond quat;
  quat = Tee.linear();
  if (useForceTorqueSensor)
  {
    Vector6d fK = readFtSensor();
    f_offset_ = transformation::transformSpatial(fK, quat);
    franka::RobotState robot_state = state_handle_->getRobotState();
    Vector6d fK_internal = Vector6d::Map(robot_state.K_F_ext_hat_K.data());
    f_offset_rs_ = transformation::transformSpatial(fK_internal, quat);
    // f_offset_rs_ = fK_internal;
  }
  else
  {
    Vector6d fK = Vector6d::Map(robot_state.K_F_ext_hat_K.data());
    f_offset_ = transformation::transformSpatial(fK, quat);
  }
  current_.force = f_offset_;
}

Vector6d OperationalSpaceController::readFtSensor()
{
  Vector6d force;
  force.head(3) = Vector3d::Map(ft_sensor_handle_->getForce());
  force.tail(3) = Vector3d::Map(ft_sensor_handle_->getTorque());
  // transform to force at EE
  // NOTE the minus sign means the force of robot acting on environment
  return -transformation::transform_wrench(force, EE_p_S_, EE_q_S_);
}

void OperationalSpaceController::setGain(const Vector6d& kp,
                                         const double& damping_ratio)
{
  // set Kp_ as type diagonal matrix and remove setIdentity
  damping_ratio_ = damping_ratio;
  Kp_target_ = Eigen::DiagonalMatrix<double, 6>(kp);
  Kd_target_ = 2 * damping_ratio * Kp_target_.cwiseSqrt();
}

void OperationalSpaceController::setGain(const Vector6d& kp,
                                         const Vector6d& damping_ratio)
{
  // set Kp_ as type diagonal matrix and remove setIdentity
  // damping_ratio_ = damping_ratio;
  Kp_target_ = Eigen::DiagonalMatrix<double, 6>(kp);
  Kd_target_ = Eigen::DiagonalMatrix<double, 6>(
      2 * damping_ratio.cwiseProduct(kp.cwiseSqrt()));
}

void OperationalSpaceController::setReferenceJointNullspace()
{
  franka::RobotState state = state_handle_->getRobotState();
  theta_reference_ = Vector7d::Map(state.q.data());
}

Vector7d OperationalSpaceController::forceBasedDecouple()
{
  // position control
  // Vector6d u_position = inertia_ee_ * S_ * (Kp_ * error_ + Kd_ *
  // error_dot_);
  // ---- DECOUPLE VER 1
  // Vector3d u_pos = inertia_ee_pos_ * S_.topLeftCorner(3, 3) *
  //                  (Kp_.topLeftCorner(3, 3) * error_.head(3) +
  //                   Kd_.topLeftCorner(3, 3) * error_dot_.head(3));
  // Vector3d u_rot = inertia_ee_rot_ * S_.bottomRightCorner(3, 3) *
  //                  (Kp_.bottomRightCorner(3, 3) * error_.tail(3) +
  //                   Kd_.bottomRightCorner(3, 3) * error_dot_.tail(3));

  // ---- DECOUPLE VER 2
  Vector3d u_pos = inertia_ee_.topLeftCorner(3, 3) * S_.topLeftCorner(3, 3) *
                   (Kp_.topLeftCorner(3, 3) * error_.head(3) +
                    Kd_.topLeftCorner(3, 3) * error_dot_.head(3));
  Vector3d u_rot = inertia_ee_.bottomRightCorner(3, 3) *
                   S_.bottomRightCorner(3, 3) *
                   (Kp_.bottomRightCorner(3, 3) * error_.tail(3) +
                    Kd_.bottomRightCorner(3, 3) * error_dot_.tail(3));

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
  Matrix7d nullspace_matrix =
      mass_matrix_ * (IDENTITY_7X7 - jacobian_pinv_ * jacobian_);
  // Matrix7d nullspace_matrix = IDENTITY_7X7 - jacobian_pinv_ * jacobian_;
  Vector7d tau_null =
      Kp_nullspace_ * (theta_reference_ - theta_) - Kd_nullspace_ * dq_filter_;

  // tau_cmd = jacobian_.transpose() * (u_position + u_force) + coriolis_ +
  //           nullspace_matrix * tau_null;
  Vector7d tau_cmd;
  tau_cmd = jacobian_.topRows(3).transpose() * u_pos +
            jacobian_.bottomRows(3).transpose() * u_rot +
            nullspace_matrix * tau_null;
  return tau_cmd;
}

Vector7d OperationalSpaceController::pdControl()
{
  Vector7d tau_cmd =
      jacobian_.transpose() * S_ * (Kp_ * error_ + Kd_ * error_dot_);
  return tau_cmd;
}

Vector7d OperationalSpaceController::forceBased()
{
  // position control
  Vector6d u = inertia_ee_ * S_ * (Kp_ * error_ + Kd_ * error_dot_);
  Vector7d tau_cmd;
  tau_cmd = jacobian_.transpose() * u;

  // nullspace torque
  Matrix7d nullspace_matrix =
      mass_matrix_ * (IDENTITY_7X7 - jacobian_pinv_ * jacobian_);
  // Matrix7d nullspace_matrix = IDENTITY_7X7 - jacobian_pinv_ * jacobian_;
  Vector7d tau_null =
      Kp_nullspace_ * (theta_reference_ - theta_) - Kd_nullspace_ * dq_filter_;

  return tau_cmd + nullspace_matrix * tau_null;
}

Vector7d OperationalSpaceController::accelerationBased()
{
  Vector7d tau_cmd, tau_nullspace;
  tau_cmd =
      mass_matrix_ * jacobian_pinv_ * S_ * (Kp_ * error_ + Kd_ * error_dot_);
  Matrix7d nullspace_matrix =
      mass_matrix_ * (IDENTITY_7X7 - jacobian_pinv_ * jacobian_);
  tau_nullspace =
      Kp_nullspace_ * (theta_reference_ - theta_) - Kd_nullspace_ * dq_filter_;
  return tau_cmd + nullspace_matrix * tau_nullspace;
}
}  // namespace os_controller
