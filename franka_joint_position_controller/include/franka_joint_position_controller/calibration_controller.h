#include <controller_interface/multi_interface_controller.h>
#include <franka_hw/franka_model_interface.h>
#include <franka_hw/franka_state_interface.h>
#include <franka_hw/trigger_rate.h>
#include <franka_joint_position_controller/FrankaSimpleState.h>
#include <hardware_interface/joint_command_interface.h>
#include <hardware_interface/robot_hw.h>
#include <realtime_tools/realtime_publisher.h>

#include "excitation_trajectory.h"

class CalibrationController
    : public controller_interface::MultiInterfaceController<
          hardware_interface::EffortJointInterface,
          franka_hw::FrankaStateInterface, franka_hw::FrankaModelInterface>
{
 public:
  bool init(hardware_interface::RobotHW *robot_hw,
            ros::NodeHandle &nh) override;
  void starting(const ros::Time &) override;
  void update(const ros::Time &, const ros::Duration &period) override;

 private:
  // Saturation
  std::array<double, 7> saturateTorqueRate(
      const std::array<double, 7> &tau_d_calculated,
      const std::array<double, 7>
          &tau_J_d);  // NOLINT (readability-identifier-naming)

  std::unique_ptr<franka_hw::FrankaModelHandle> model_handle_;
  std::unique_ptr<franka_hw::FrankaStateHandle> state_handle_;
  std::vector<hardware_interface::JointHandle> joint_handles_;

  static constexpr double kDeltaTauMax{1.0};
  // filter gain
  static constexpr double alpha_{0.99};

  // desired motion
  std::array<double, 7> qd_;
  std::array<double, 7> dqd_;
  // excitation trajectory
  ExcitationTrajectory traj_;
  const double length_{21};
  // time
  double elapsed_time_;

  std::vector<double> k_gains_;
  std::vector<double> d_gains_;
  double coriolis_factor_{1.0};
  std::array<double, 7> dq_filtered_;

  franka_hw::TriggerRate rate_trigger_{1.0};
  realtime_tools::RealtimePublisher<
      franka_joint_position_controller::FrankaSimpleState>
      state_publisher_;
};
