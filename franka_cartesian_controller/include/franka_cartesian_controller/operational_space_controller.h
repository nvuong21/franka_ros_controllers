// TODO
// - add gain target (update by moving average at each command call)

#pragma once

#include <franka_cartesian_controller/utils.h>
#include <franka_hw/franka_model_interface.h>
#include <franka_hw/franka_state_interface.h>
#include <hardware_interface/force_torque_sensor_interface.h>
// operational space controller:
// https://cs.stanford.edu/groups/manips/publications/pdfs/Khatib_1987_RA.pdf
//
// input: desired eef position, orientation, velocity and force, a selection
// matrix to define
//        which degree of freedom that perform motion control
// output: joint torque
class OperationalSpaceController {
 public:
  struct EndEffectorState {
    EndEffectorState() {
      position.setZero();
      quaternion.setIdentity();
      euler_angles.setZero();
      velocity.setZero();
      force.setZero();
    }

    void setToCurrent(const franka::RobotState& robot_state) {
      Eigen::Affine3d Tee(Eigen::Matrix4d::Map(robot_state.O_T_EE.data()));
      position = Tee.translation();
      quaternion = Tee.linear();
      euler_angles = Tee.linear().eulerAngles(0, 1, 2);
      velocity.setZero();
      Vector6d fK = Vector6d::Map(robot_state.K_F_ext_hat_K.data());
      force = transformation::transformSpatial(fK, quaternion);
      // force = fK;
    }
    void setToCurrent(const franka::RobotState& robot_state,
                      const Vector6d& f) {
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

  // constructor
  OperationalSpaceController(
      std::shared_ptr<franka_hw::FrankaStateHandle> state_handle,
      std::shared_ptr<franka_hw::FrankaModelHandle> model_handle,
      Vector6d kp,
      double damping_ratio,
      Vector7d kp_nullspace) {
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
    damping_ratio_ = 0;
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
  }
  OperationalSpaceController(
      std::shared_ptr<franka_hw::FrankaStateHandle> state_handle,
      std::shared_ptr<franka_hw::FrankaModelHandle> model_handle,
      std::shared_ptr<hardware_interface::ForceTorqueSensorHandle>
          ft_sensor_handle,
      Vector6d kp,
      double damping_ratio,
      Vector7d kp_nullspace)
      : OperationalSpaceController(state_handle,
                                   model_handle,
                                   kp,
                                   damping_ratio,
                                   kp_nullspace) {
    ft_sensor_handle_ = ft_sensor_handle;
    useForceTorqueSensor = true;
  }

  ~OperationalSpaceController() {}

  // compute joint torque output from input
  Vector7d forward(const Vector3d& pd,
                   const Quaterniond& qd,
                   const Vector6d& vd = Vector6d::Zero(),
                   const Vector6d& fd = Vector6d::Zero(),
                   const Matrix6d& Sd = Matrix6d::Identity());
  // update state is separated from forward because one may need to
  // update state, calculate other stuffs, then forward controller
  Vector7d updateAndForward(const Vector3d& pd,
                            const Quaterniond& qd,
                            const Vector6d& vd = Vector6d::Zero(),
                            const Vector6d& fd = Vector6d::Zero(),
                            const Matrix6d& Sd = Matrix6d::Identity()) {
    updateState();
    return forward(pd, qd, vd, fd, Sd);
  }

  // set start controller
  void start();
  void stop() { isRunning = false; }
  void resetOffsetForce() {
    franka::RobotState robot_state = state_handle_->getRobotState();
    Eigen::Affine3d Tee(Eigen::Matrix4d::Map(robot_state.O_T_EE.data()));
    Quaterniond quat;
    quat = Tee.linear();
    if (useForceTorqueSensor) {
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
  Vector6d readFtSensor() {
    Vector6d force;
    force.head(3) = Vector3d::Map(ft_sensor_handle_->getForce());
    force.tail(3) = Vector3d::Map(ft_sensor_handle_->getTorque());
    // transform to force at EE
    // NOTE the minus sign means the force of robot acting on environment
    return -transformation::transform_wrench(force, EE_p_S_, EE_q_S_);
  }

  void updateState();

  // setters
  void setGain(const Vector6d& kp) { setGain(kp, 1.0); }

  void setGain(const Vector6d& kp, const double& damping_ratio) {
    // set Kp_ as type diagonal matrix and remove setIdentity
    damping_ratio_ = damping_ratio;
    Kp_target_ = Eigen::DiagonalMatrix<double, 6>(kp);
    Kd_target_ = 2 * damping_ratio * Kp_target_.cwiseSqrt();
  }

  void setReferenceJointNullspace() {
    franka::RobotState state = state_handle_->getRobotState();
    theta_reference_ = Vector7d::Map(state.q.data());
  }

  // getters
  Vector6d getStiffnessVector() { return Kp_.diagonal(); }
  double getDampingRatio() { return damping_ratio_; }

  Vector3d getPositionCommand() { return pc_; }
  void getPositionCommand(std::vector<double>& out) {
    eigen_utils::mapEigenToStdVector<Vector3d>(out, pc_);
  }

  Quaterniond getOrientationCommand() { return qc_; }
  void getOrientationCommand(std::vector<double>& out) {
    std::vector<double> qvec;
    qvec.push_back(qc_.w());
    qvec.push_back(qc_.x());
    qvec.push_back(qc_.y());
    qvec.push_back(qc_.z());
    out = qvec;
  }
  void getEulerAnglesCommand(std::vector<double>& out) {
    eigen_utils::mapEigenToStdVector<Vector3d>(out, desired_.euler_angles);
  }

  Vector6d getVelocityCommand() { return desired_.velocity; }
  void getVelocityCommand(std::vector<double>& out) {
    eigen_utils::mapEigenToStdVector<Vector6d>(out, desired_.velocity);
  }

  Vector6d getForceCommand() { return desired_.force; }
  void getForceCommand(std::vector<double>& out) {
    eigen_utils::mapEigenToStdVector<Vector6d>(out, desired_.force);
  }

  Vector3d getPositionFeedback() { return current_.position; }
  void getPositionFeedback(std::vector<double>& out) {
    eigen_utils::mapEigenToStdVector<Vector3d>(out, current_.position);
  }

  Quaterniond getOrientationFeedback() { return current_.quaternion; }
  void getOrientationFeedback(std::vector<double>& out) {
    std::vector<double> qvec;
    qvec.push_back(current_.quaternion.w());
    qvec.push_back(current_.quaternion.x());
    qvec.push_back(current_.quaternion.y());
    qvec.push_back(current_.quaternion.z());
    out = qvec;
  }
  void getEulerAnglesFeedback(std::vector<double>& out) {
    eigen_utils::mapEigenToStdVector<Vector3d>(out, current_.euler_angles);
  }

  Vector6d getVelocityFeedback() { return current_.velocity; }
  void getVelocityFeedback(std::vector<double>& out) {
    eigen_utils::mapEigenToStdVector<Vector6d>(out, current_.velocity);
  }

  Vector6d getForceFeedback() { return current_.force - f_offset_; }
  void getForceFeedback(std::vector<double>& out) {
    eigen_utils::mapEigenToStdVector<Vector6d>(out, current_.force - f_offset_);
  }
  Vector6d getInternalForceMeasure()
  {
    if (useForceTorqueSensor)
      return f_rs_ - f_offset_rs_;
    else
      return getForceFeedback();
  }
  void getInternalForceMeasure(std::vector<double> &out)
  {
    if (useForceTorqueSensor)
      eigen_utils::mapEigenToStdVector<Vector6d>(out, f_rs_ - f_offset_rs_);
    else
      getForceFeedback(out);
  }

  void getPositionControlError(std::vector<double>& out) {
    eigen_utils::mapEigenToStdVector<Vector6d>(out, error_);
  }
  void getJointPosition(std::vector<double>& out) {
    eigen_utils::mapEigenToStdVector<Vector7d>(out, theta_);
  }
  Matrix6d getSelectionMatrix() { return S_; }

  Vector7d getPrevTauCmd() {
    franka::RobotState robot_state = state_handle_->getRobotState();
    Vector7d prev_tau_cmd(Vector7d::Map(robot_state.tau_J_d.data()));
    return prev_tau_cmd;
  }

 protected:
  // handles to get robot states
  std::shared_ptr<franka_hw::FrankaStateHandle> state_handle_;
  std::shared_ptr<franka_hw::FrankaModelHandle> model_handle_;

  // controller states
  // command error
  // Vector6d er_;
  // Vector6d er_dot_;

  // controller input
  EndEffectorState desired_;
  Matrix6d S_;  // selection matrix
  // feedbacks, force and velocity is filtered by low pass filter
  EndEffectorState current_;
  Vector6d error_;
  Vector6d error_dot_;
  // offset force
  Vector6d f_offset_;
  // force from robot_state
  Vector6d f_rs_;
  Vector6d f_offset_rs_;

  // compliant frame (set to current eef position in the force
  // control direction)
  Vector3d pc_;
  Quaterniond qc_;

  // controller gain
  Matrix6d Kp_;
  Matrix6d Kd_;
  double damping_ratio_;
  // default gain
  Vector6d kp_vector_default_;
  double damping_ratio_default_;
  // target
  Matrix6d Kp_target_;
  Matrix6d Kd_target_;
  // nullspace
  Matrix7d Kp_nullspace_;
  Matrix7d Kd_nullspace_;
  Vector7d theta_reference_;  // reference joint position
  Vector7d theta_;            // current joint pos

  Vector7d dq_filter_;
  Eigen::Matrix<double, 6, 7> jacobian_;
  // weighted pseudo inverse of jacobian
  Eigen::Matrix<double, 7, 6> jacobian_pinv_;
  Matrix7d mass_matrix_;
  Matrix6d inertia_ee_;      // end-effector inertia
  Matrix3d inertia_ee_pos_;  // end-effector inertia
  Matrix3d inertia_ee_rot_;  // end-effector inertia
  Vector7d coriolis_;
  Vector7d prev_tau_cmd_;

  // force torque sensor
  bool useForceTorqueSensor;
  std::shared_ptr<hardware_interface::ForceTorqueSensorHandle>
      ft_sensor_handle_;
  // sensor frame in end-effector
  Vector3d EE_p_S_;
  Quaterniond EE_q_S_;

  // controller state
  bool isRunning;

  // -- CONSTANT
  // max dtau
  const double dtau_max_{1.0};
  // low pass filter param
  const double alpha_{0.97};  // reach 95% of target after 0.3s
};