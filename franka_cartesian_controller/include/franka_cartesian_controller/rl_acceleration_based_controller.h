// TODO
// - add gain target (update by moving average at each command call)

#pragma once

#include <franka_cartesian_controller/utils.h>
#include <franka_hw/franka_model_interface.h>
#include <franka_hw/franka_state_interface.h>
#include <hardware_interface/force_torque_sensor_interface.h>


// rl acceleration-based controller:
// 
//
// input: desired eef position, orientation, velocity and force, u from RL
// matrix to define
//        which degree of freedom that perform motion control
// output: joint torque
class RLAccelerationBasedController 
{
 public:
  // State of the end effector ------------------------------------------------
  struct EndEffectorState
  {
    EndEffectorState()
    {
      position.setZero();
      quaternion.setIdentity();
      euler_angles.setZero();
      velocity.setZero();
      force.setZero();
    }

    void setToCurrent(const franka::RobotState& robot_state)
    {
      Eigen::Affine3d Tee(Eigen::Matrix4d::Map(robot_state.O_T_EE.data()));
      position = Tee.translation();
      quaternion = Tee.linear();
      euler_angles = Tee.linear().eulerAngles(0, 1, 2);
      velocity.setZero();
      Vector6d fK = Vector6d::Map(robot_state.K_F_ext_hat_K.data());
      force = transformation::transformSpatial(fK, quaternion);
      // force = fK;
    }
    void setToCurrent(const franka::RobotState& robot_state, const Vector6d& f)
    {
      Eigen::Affine3d Tee(Eigen::Matrix4d::Map(robot_state.O_T_EE.data()));
      position = Tee.translation();
      quaternion = Tee.linear();
      euler_angles = Tee.linear().eulerAngles(0, 1, 2);
      velocity.setZero();
      force = f;
    }
    Vector3d position;
    Quaterniond quaternion;
    Vector3d euler_angles;  // yaw, pitch, roll euler angles
    Vector6d velocity;
    Vector6d force;
  };

  // Controller ---- constructor--------------------------------------------------------------
  RLAccelerationBasedController(
      std::shared_ptr<franka_hw::FrankaStateHandle> state_handle,
      std::shared_ptr<franka_hw::FrankaModelHandle> model_handle, 
      Vector6d kp, Vector6d kd, Vector6d kf)
  {
    state_handle_ = state_handle;
    model_handle_ = model_handle;
    // set gain
    Kp_ = kp.asDiagonal();
    Kd_ = kd.asDiagonal();
    Kf_ = kf.asDiagonal();

    // Kp_nullspace_ = Eigen::DiagonalMatrix<double, 7>(kp_nullspace);
    // Kd_nullspace_ = Eigen::DiagonalMatrix<double, 7>(kd_nullspace);

    desired_ = EndEffectorState();
    current_ = EndEffectorState();

    f_offset_.setZero();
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
  }

  RLAccelerationBasedController(
      std::shared_ptr<franka_hw::FrankaStateHandle> state_handle,
      std::shared_ptr<franka_hw::FrankaModelHandle> model_handle, 
      std::shared_ptr<hardware_interface::ForceTorqueSensorHandle> ft_sensor_handle,
      Vector6d kp, Vector6d kd, Vector6d kf)
      : RLAccelerationBasedController(state_handle, model_handle, kp, kd, kf)
  {
    ft_sensor_handle_ = ft_sensor_handle;
    useForceTorqueSensor = true;
  }

  ~RLAccelerationBasedController() {}

  // Controller --- compute joint torque output from input
  Vector7d forward(const Vector3d& pd, const Quaterniond& qd,
                   const Vector6d& vd = Vector6d::Zero(),
                   const Vector6d& fd = Vector6d::Zero(),
                   const Vector3d& u_rl = Vector3d::Zero());
  Vector7d updateAndForward(const Vector3d& pd, const Quaterniond& qd,
                            const Vector6d& vd = Vector6d::Zero(),
                            const Vector6d& fd = Vector6d::Zero(),
                            const Vector3d& u_rl = Vector3d::Zero())
  {
    EndEffectorState current_state = updateState();
    return forward(pd, qd, vd, fd, u_rl);
  }

  //--- start, reset, and stop----------------------------------------------------
  void start();
  void stop() { isRunning = false; }
  void resetOffsetForce()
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

    // Sensor: wrench in the end effector frame (note not the global frame yet) ------------
  Vector6d readFtSensor()
  {
    Vector6d force;
    force.head(3) = Vector3d::Map(ft_sensor_handle_->getForce());
    force.tail(3) = Vector3d::Map(ft_sensor_handle_->getTorque());
    // transform to force at EE
    // NOTE the minus sign means the force of robot acting on environment
    return -transformation::transform_wrench(force, EE_p_S_, EE_q_S_);
  }


  // Set parameters ----------------------------------------------------------------------
  void setGain(const Vector6d& kp, const Vector6d& kd, const Vector6d& kf) 
  { Kp_ = kp.asDiagonal(); 
    Kd_ = kd.asDiagonal();
    Kf_ = kf.asDiagonal();
  }

 
  EndEffectorState updateState();

  Vector3d getPositionFeedback() { return current_.position; }
  void getPositionFeedback(std::vector<double>& out)
  {
    eigen_utils::mapEigenToStdVector<Vector3d>(out, current_.position);
  }

  Quaterniond getOrientationFeedback() { return current_.quaternion; }
  void getOrientationFeedback(std::vector<double>& out)
  {
    std::vector<double> qvec;
    qvec.push_back(current_.quaternion.w());
    qvec.push_back(current_.quaternion.x());
    qvec.push_back(current_.quaternion.y());
    qvec.push_back(current_.quaternion.z());
    out = qvec;
  }
  void getEulerAnglesFeedback(std::vector<double>& out)
  {
    eigen_utils::mapEigenToStdVector<Vector3d>(out, current_.euler_angles);
  }

  Vector6d getVelocityFeedback() { return current_.velocity; }
  void getVelocityFeedback(std::vector<double>& out)
  {
    eigen_utils::mapEigenToStdVector<Vector6d>(out, current_.velocity);
  }


  Vector6d getForceFeedback() { return current_.force - f_offset_; }
  void getForceFeedback(std::vector<double>& out)
  {
    eigen_utils::mapEigenToStdVector<Vector6d>(out, current_.force - f_offset_);
  }
  Vector6d getInternalForceMeasure()
  {
    if (useForceTorqueSensor)
      return f_rs_ - f_offset_rs_;
    else
      return getForceFeedback();
  }

 protected:

  // handles to get robot states and sensor data.
  std::shared_ptr<franka_hw::FrankaStateHandle> state_handle_;
  std::shared_ptr<franka_hw::FrankaModelHandle> model_handle_;
  std::shared_ptr<hardware_interface::ForceTorqueSensorHandle> ft_sensor_handle_;

  // Desired state 
  EndEffectorState desired_;


  // Command from RL
  Vector3d u_rl_;

  // force and velocity is filtered by low pass filter
  EndEffectorState current_;
  Vector6d error_;
  Vector6d error_dot_;

  // offset force
  Vector6d f_offset_;

  // force from robot_state
  Vector6d f_rs_;
  Vector6d f_offset_rs_;

  // controller gain
  Matrix6d Kp_;
  Matrix6d Kd_;
  Matrix6d Kf_;

  // dq (filtered to compute v)
  Vector7d dq_filter_;

  Eigen::Matrix<double, 6, 7> jacobian_;
  Matrix7d mass_matrix_;
  Vector7d coriolis_;
  Vector7d prev_tau_cmd_;

  // sensor frame in end-effector
  Vector3d EE_p_S_;
  Quaterniond EE_q_S_;

  // controller state
  bool isRunning;
  bool useForceTorqueSensor;
  // -- CONSTANT
  // max dtau
  const double dtau_max_{1.0};
  // low pass filter param
  const double alpha_{0.97};  // reach 95% of target after 0.3s


};