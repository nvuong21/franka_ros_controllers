#include <franka_cartesian_controller/rl_acceleration_based_controller.h>
#include <franka_cartesian_controller/pseudo_inversion.h>
#include <pluginlib/class_list_macros.h>


// Controller Functions ------------------------------------------------------------------------------------------------------


  // controller: initialize (filers and offsets) ---------------------------------------
void RLAccelerationBasedController::start()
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
  isRunning = true;
  dq_filter_.setZero();
  u_force_.setZero();
  a_pos_.setZero();
  a_rot_.setZero();

}

  // Controller: compute torque -------------------------------------------------------------------------
Vector7d RLAccelerationBasedController::forward(const Vector3d& pd,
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
    u_rl_ = u_rl;  
    desired_.position = pd;
    desired_.quaternion = qd;
    desired_.euler_angles = qd.toRotationMatrix().eulerAngles(0, 1, 2);
    for (size_t i = 0; i < 3; i++)
    {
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


    // ROS_DEBUG_STREAM_THROTTLE(1., "position_err: "<<error_.head(3));
    // ROS_DEBUG_STREAM_THROTTLE(1., "velocity_err: "<<error_dot_);
    // ROS_DEBUG_STREAM_THROTTLE(1., 'desired_velocity: '<<desired_.velocity)


    // position PD control
    a_pos_ = Kp_.topLeftCorner(3, 3) * error_.head(3) +
                      Kd_.topLeftCorner(3, 3) * error_dot_.head(3);
    a_rot_ = Kp_.bottomRightCorner(3, 3) * error_.tail(3) +
                      Kd_.bottomRightCorner(3, 3) * error_dot_.tail(3);

    // force P controler
    Vector6d ef = desired_.force-(current_.force-f_offset_);
    // for (int i = 0; i < 6; ++i)
    // { 
    //   if (std::abs(ef[i]) < 0.8)
    //   {
    //     ef[i]=0.;
    //   }
    // }
    // ROS_DEBUG_STREAM_THROTTLE(1., "force error: "<<ef);
    // ROS_DEBUG_STREAM_THROTTLE(1., "desired force: "<<desired_.force);
    
    u_force_ = Kf_ * ef;


    Eigen::MatrixXd jacobian_pinv_;
    pseudoInverse(jacobian_, jacobian_pinv_, true);
    
    // ======================== TODO ==================================================
    // ============== (1) dot_J*dot_q; (2) Null space ================================
    tau_cmd = mass_matrix_ * (jacobian_pinv_.leftCols(3) * (a_pos_ + u_rl_) + 
              jacobian_pinv_.rightCols(3) * a_rot_ ) + mass_matrix_*jacobian_pinv_*u_force_ + coriolis_;

    // saturate torque
    saturateTorqueRate(tau_cmd, prev_tau_cmd_, dtau_max_);
  }
  return tau_cmd;
}


// Controller: update current dynamic info. 
RLAccelerationBasedController::EndEffectorState RLAccelerationBasedController::updateState()
{ 
  // Current Pose 
  franka::RobotState robot_state = state_handle_->getRobotState();
  Eigen::Affine3d Tee(Eigen::Matrix4d::Map(robot_state.O_T_EE.data()));
  current_.position = Tee.translation();
  current_.quaternion = Tee.linear();
  current_.euler_angles = Tee.linear().eulerAngles(0, 1, 2);
  for (size_t i = 0; i < 3; i++)
  {
    if (current_.euler_angles(i) <= -M_PI / 2)
    {
      current_.euler_angles(i) += M_PI;
    }
    else if (current_.euler_angles(i) > M_PI / 2)
    {
      current_.euler_angles(i) -= M_PI;
    }
  }

  current_.q_record = Vector7d::Map(robot_state.q.data());
  Vector7d dq(Vector7d::Map(robot_state.dq.data()));
  dq_filter_ = (1 - alpha_) * dq_filter_ + alpha_ * dq;

  current_.dq_record = dq_filter_;
  current_.dq_raw_record = dq;
  
  

  // Current wrench (filtered)
  Vector6d force;
  if (useForceTorqueSensor)
  {
    force = transformation::transformSpatial(readFtSensor(), current_.quaternion);
    current_.force_raw_record = force;
    // ROS_DEBUG_STREAM_THROTTLE(1., "force "<<std::endl << force);
    Vector6d fK(Vector6d::Map(robot_state.K_F_ext_hat_K.data()));
    Vector6d current_force_rs = transformation::transformSpatial(fK, current_.quaternion);
    f_rs_ = (1 - alpha_) * f_rs_ + alpha_ * current_force_rs;
    // f_rs_ = (1 - alpha_) * f_rs_ + alpha_ * fK;
  }
  else
  {
    Vector6d fK = Vector6d::Map(robot_state.K_F_ext_hat_K.data());
    force = transformation::transformSpatial(fK, current_.quaternion);
    current_.force_raw_record = force;
  }
  
  current_.force = (1 - alpha_) * current_.force + alpha_ * force;

  // Current Jacobian (dx = J dq)
  std::array<double, 42> jacobian_array = model_handle_->getZeroJacobian(franka::Frame::kEndEffector);
  jacobian_ = Eigen::Matrix<double, 6, 7>::Map(jacobian_array.data());

  // Current velocity (computed from dq via Jacobian; dq is filtered.)
  current_.velocity = jacobian_ * dq_filter_;

  std::array<double, 7> coriolis_array = model_handle_->getCoriolis();
  Eigen::Map<Vector7d> coriolis(coriolis_array.data());

  std::array<double, 49> mass_array = model_handle_->getMass();
  mass_matrix_ = Matrix7d::Map(mass_array.data());

  prev_tau_cmd_ = Vector7d::Map(robot_state.tau_J_d.data());

  auto current_state = current_;

  return current_state;
}


