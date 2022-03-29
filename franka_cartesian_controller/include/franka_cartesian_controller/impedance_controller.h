// TODO
// - add gain target (update by moving average at each command call)

#pragma once

#include <franka_cartesian_controller/utils.h>
#include <franka_hw/franka_model_interface.h>
#include <franka_hw/franka_state_interface.h>
#include <hardware_interface/force_torque_sensor_interface.h>

#include <controller_interface/multi_interface_controller.h>
#include <franka_cartesian_controller/EndEffectorStateStamped.h>
#include <franka_cartesian_controller/MotionGeneratorCommand.h>
#include <franka_cartesian_controller/MotionPrimitiveInfo.h>
#include <franka_cartesian_controller/OSCControllerState.h>
#include <franka_cartesian_controller/motion_primitives.h>
#include <franka_cartesian_controller/operational_space_controller.h>
#include <franka_hw/franka_model_interface.h>
#include <franka_hw/franka_state_interface.h>
#include <franka_hw/trigger_rate.h>
#include <geometry_msgs/Transform.h>
#include <hardware_interface/force_torque_sensor_interface.h>
#include <hardware_interface/joint_command_interface.h>
#include <hardware_interface/robot_hw.h>
#include <realtime_tools/realtime_box.h>
#include <realtime_tools/realtime_buffer.h>
#include <realtime_tools/realtime_publisher.h>
#include <ros/time.h>
#include <std_srvs/Trigger.h>




// impedance controller:
// 
//
// input: desired eef position, orientation, velocity and force, u from RL
// matrix to define
//        which degree of freedom that perform motion control
// output: joint torque
class ImpedanceController: public controller_interface::MultiInterfaceController<
                            franka_hw::FrankaModelInterface,
                            hardware_interface::EffortJointInterface,
                            franka_hw::FrankaStateInterface,
                            hardware_interface::ForceTorqueSensorInterface>
{
 public:

  //--------------- Interface for Ros --------------------------------------------------------------------
  bool init(hardware_interface::RobotHW* robot_hw, ros::NodeHandle& root_nh,
            ros::NodeHandle& controller_nh) override;
  void starting(const ros::Time&) override;
  void update(const ros::Time&, const ros::Duration& period) override;

  //--------------- Controller -----------------------------------------------------------------------------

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

    void updateState();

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
  ImpedanceController(
      std::shared_ptr<franka_hw::FrankaStateHandle> state_handle,
      std::shared_ptr<franka_hw::FrankaModelHandle> model_handle, 
      Vector6d kp, Vector6d kd, Vector6d kf)
  {
    state_handle_ = state_handle;
    model_handle_ = model_handle;
    ft_sensor_handle_ = ft_sensor_handle;
    // set gain
    Kp_ = kp.asDiagonal();
    Kd_ = kd.asDiagonal();
    Kf_ = kf.asDiagonal();

    // Kp_nullspace_ = Eigen::DiagonalMatrix<double, 7>(kp_nullspace);
    // Kd_nullspace_ = Eigen::DiagonalMatrix<double, 7>(kd_nullspace);

    desired_ = EndEffectorState();
    current_ = EndEffectorState();

    f_offset_.setZero();
    pc_.setZero();
    qc_.setIdentity();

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

  ImpedanceController(
      std::shared_ptr<franka_hw::FrankaStateHandle> state_handle,
      std::shared_ptr<franka_hw::FrankaModelHandle> model_handle, 
      std::shared_ptr<hardware_interface::ForceTorqueSensorHandle> ft_sensor_handle,
      Vector6d kp, Vector6d kd, Vector6d kf)
      : OperationalSpaceController(state_handle, model_handle, kp, kd, kf)
  {
    ft_sensor_handle_ = ft_sensor_handle;
    useForceTorqueSensor = true;
  }

  ~ImpedanceController() {}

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
    updateState();
    return forward(pd, qd, vd, fd, u_rl);
  }

    // Controller --- start, reset, and stop----------------------------------------------------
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

 

  // Read data ----------------------------------------------------------------------------


 protected:

  // Controller --------------------------------------------------------------------------------------------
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

  // -- CONSTANT
  // max dtau
  const double dtau_max_{1.0};
  // low pass filter param
  const double alpha_{0.97};  // reach 95% of target after 0.3s


  // ROS interface -----------------------------------------------------------------------------------------------------------

  ros::Subscriber sub_command_;
  realtime_tools::RealtimeBuffer<std::vector<double>> command_buffer_;
  // bool executeCommand(franka_common_msgs::JointPositionCommand::Request &req,
  //                     franka_common_msgs::JointPositionCommand::Response
  //                     &res);

  void commandCB(const std_msgs::Float64MultiArrayConstPtr &msg)
  {
    if (msg->data.size() != 16)
    {
      ROS_ERROR_STREAM("Dimension of command ("
                       << msg->data.size()
                       << ") does not match desired_location(3) + desired_rotation(4)+desired_force(6)+u_rl(3) = " << 7
                       << "! Not executing!");
      return;
    }
    command_buffer_.writeFromNonRT(msg->data);
  }


 private:
  // ROS interface --------------------------------------------------------------------------------------------------------
    // joint handles to send command
  std::vector<hardware_interface::JointHandle> joint_handles_;

    // publish rate
  franka_hw::TriggerRate publish_rate_;

    // publisher (end-effector state)
  realtime_tools::RealtimePublisher<EndEffectorStateStamped> eef_task_publisher_;


};