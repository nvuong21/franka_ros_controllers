#include <controller_interface/multi_interface_controller.h>
#include <dynamic_reconfigure/server.h>
#include <franka_cartesian_controller/MotionPrimitiveInfo.h>
#include <franka_cartesian_controller/OSCControllerState.h>
#include <franka_cartesian_controller/TuningGainConfig.h>
#include <franka_cartesian_controller/motion_primitives.h>
#include <franka_cartesian_controller/operational_space_controller.h>
#include <franka_hw/franka_model_interface.h>
#include <franka_hw/franka_state_interface.h>
#include <franka_hw/trigger_rate.h>
#include <hardware_interface/force_torque_sensor_interface.h>
#include <hardware_interface/joint_command_interface.h>
#include <realtime_tools/realtime_publisher.h>

namespace franka_cartesian_controller
{
class GainTuner : public controller_interface::MultiInterfaceController<
                      franka_hw::FrankaModelInterface,
                      hardware_interface::EffortJointInterface,
                      franka_hw::FrankaStateInterface>
{
 public:
  // require for ROS
  bool init(hardware_interface::RobotHW* robot_hw, ros::NodeHandle& root_nh,
            ros::NodeHandle& controller_nh) override;
  void starting(const ros::Time&) override;
  void update(const ros::Time&, const ros::Duration& period) override;

 private:
  void publish(const double& time);
  // joint handles to send command
  std::shared_ptr<franka_hw::FrankaStateHandle> state_handle_;
  std::shared_ptr<franka_hw::FrankaModelHandle> model_handle_;
  std::vector<hardware_interface::JointHandle> joint_handles_;
  // controller
  std::shared_ptr<os_controller::OperationalSpaceController> controller_;
  // motion primitive
  std::shared_ptr<motion_primitive::MoveToPose> move_to_pose_motion_;
  // publisher
  // publish rate
  franka_hw::TriggerRate publish_rate_;
  realtime_tools::RealtimePublisher<OSCControllerState>
      controller_state_publisher_;
  realtime_tools::RealtimePublisher<MotionPrimitiveInfo> mp_status_publisher_;

  // dynamic reconfigure
  std::unique_ptr<dynamic_reconfigure::Server<
      franka_cartesian_controller::TuningGainConfig>>
      dynamic_server_tuning_params_;
  ros::NodeHandle dynamic_reconfigure_node_;
  void tuningParamCallback(
      franka_cartesian_controller::TuningGainConfig& config, uint32_t level);
  Vector6d server_kp_, server_dr_;
  double speed_, elapsed_time_;

  std::string motion_type_, motion_plane_;
  Vector3d posA_, posB_;
  Quaterniond quatA_, quatB_;
  double speed_factor_;
  int delay_steps_;
  // sin
  Vector3d pos_reference_;
  Quaterniond quat_reference_;
  const double T_ = 5;
  bool isWaypointA;
  FixedSizeContainer<Vector3d> pos_error_buffer_;
};
}  // namespace franka_cartesian_controller