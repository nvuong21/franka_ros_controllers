#include <controller_interface/controller_base.h>
#include <franka_joint_position_controller/calibration_controller.h>
#include <pluginlib/class_list_macros.hpp>
#include <ros/time.h>

bool CalibrationController::init(hardware_interface::RobotHW *robot_hw,
                                 ros::NodeHandle &nh)
{
  std::string arm_id;
  nh.getParam("arm_id", arm_id);
  std::vector<std::string> joint_names;
  nh.getParam("joint_names", joint_names);
  nh.getParam("k_gains", k_gains_);
  nh.getParam("d_gains", d_gains_);
  double publish_rate(100.0);
  nh.getParam("publish_rate", publish_rate);
  rate_trigger_ = franka_hw::TriggerRate(publish_rate);
  nh.getParam("coriolis_factor", coriolis_factor_);

  auto *model_interface = robot_hw->get<franka_hw::FrankaModelInterface>();
  model_handle_ = std::make_unique<franka_hw::FrankaModelHandle>(
      model_interface->getHandle(arm_id + "_model"));
  auto *state_interface = robot_hw->get<franka_hw::FrankaStateInterface>();
  state_handle_ = std::make_unique<franka_hw::FrankaStateHandle>(
      state_interface->getHandle(arm_id + "_robot"));
  auto *effort_joint_interface =
      robot_hw->get<hardware_interface::EffortJointInterface>();
  for (size_t i = 0; i < 7; ++i)
  {
    joint_handles_.push_back(effort_joint_interface->getHandle(joint_names[i]));
  }

  state_publisher_.init(nh, "state", 2);
  std::fill(dq_filtered_.begin(), dq_filtered_.end(), 0);

  traj_ = ExcitationTrajectory(length_);

  return true;
}
void CalibrationController::starting(const ros::Time &)
{
  franka::RobotState robot_state = state_handle_->getRobotState();
  for (size_t i = 0; i < 7; ++i)
  {
    qd_[i] = robot_state.q[i];
    dqd_[i] = 0.;
  }
  elapsed_time_ = 0;
}
void CalibrationController::update(const ros::Time &now,
                                   const ros::Duration &period)
{
  elapsed_time_ += period.toSec();
  franka::RobotState robot_state = state_handle_->getRobotState();
  std::array<double, 7> coriolis = model_handle_->getCoriolis();
  std::array<double, 7> gravity = model_handle_->getGravity();
  std::array<double, 7> qc = robot_state.q;
  // std::array<double, 7> tau_J_d = robot_state.tau_J_d;   // prev command
  // torque std::array<double, 49> mass = model_handle_->getMass();
  // std::array<double, 42> jacobian =
  // model_handle_->getZeroJacobian(franka::Frame::kEndEffector);
  for (size_t i = 0; i < 7; i++)
  {
    dq_filtered_[i] =
        (1 - alpha_) * dq_filtered_[i] + alpha_ * robot_state.dq[i];
  }
  // update desired value
  traj_.update(qd_, dqd_, period.toSec());

  std::array<double, 7> tau_d_calculated;
  for (size_t i = 0; i < 7; ++i)
  {
    tau_d_calculated[i] = coriolis_factor_ * coriolis[i] +
                          k_gains_[i] * (qd_[i] - qc[i]) +
                          d_gains_[i] * (dqd_[i] - dq_filtered_[i]);
  }
  // Maximum torque difference with a sampling rate of 1 kHz. The maximum torque
  // rate is 1000 * (1 / sampling_time).
  std::array<double, 7> tau_d_saturated =
      saturateTorqueRate(tau_d_calculated, robot_state.tau_J_d);
  for (size_t i = 0; i < 7; ++i)
  {
    joint_handles_[i].setCommand(tau_d_saturated[i]);
  }
  // if (rate_trigger_() && state_publisher_.trylock())
  if (state_publisher_.trylock())
  {
    // state_publisher_.msg_.stamp = ros::Time::now().toSec();
    state_publisher_.msg_.stamp = elapsed_time_;
    for (size_t i = 0; i < 7; ++i)
    {
      state_publisher_.msg_.q[i] = qc[i];
      state_publisher_.msg_.dq[i] = dq_filtered_[i];
      state_publisher_.msg_.qd[i] = qd_[i];
      state_publisher_.msg_.dqd[i] = dqd_[i];
      state_publisher_.msg_.tau[i] = robot_state.tau_J[i] - gravity[i];
      state_publisher_.msg_.tau_d[i] =
          tau_d_saturated[i] - coriolis_factor_ * coriolis[i];
      state_publisher_.msg_.coriolis[i] = coriolis[i];
      state_publisher_.msg_.gravity[i] = gravity[i];
      // state_publisher_.msg_.tau_d_processed[i] = robot_state.tau_J_d[i];
    }
    // for (size_t i = 0; i < 42; ++i)
    // {
    //   state_publisher_.msg_.jacobian[i] = jacobian[i];
    // }
    // for (size_t i = 0; i < 49; ++i)
    // {
    //   state_publisher_.msg_.mass[i] = mass[i];
    // }
    state_publisher_.unlockAndPublish();
  }
}

std::array<double, 7> CalibrationController::saturateTorqueRate(
    const std::array<double, 7> &tau_d_calculated,
    const std::array<double, 7> &tau_J_d)
{  // NOLINT (readability-identifier-naming)
  std::array<double, 7> tau_d_saturated{};
  for (size_t i = 0; i < 7; i++)
  {
    double difference = tau_d_calculated[i] - tau_J_d[i];
    tau_d_saturated[i] =
        tau_J_d[i] +
        std::max(std::min(difference, kDeltaTauMax), -kDeltaTauMax);
  }
  return tau_d_saturated;
}

PLUGINLIB_EXPORT_CLASS(CalibrationController,
                       controller_interface::ControllerBase)
