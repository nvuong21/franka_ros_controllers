// TODO add service to reset internal state
#include <controller_interface/multi_interface_controller.h>
#include <franka_cartesian_controller/operational_space_controller.h>
#include <franka_hw/franka_model_interface.h>
#include <franka_hw/franka_state_interface.h>
#include <franka_hw/trigger_rate.h>
#include <hardware_interface/joint_command_interface.h>
#include <hardware_interface/robot_hw.h>

class OSCRosController : public controller_interface::MultiInterfaceController<
                             franka_hw::FrankaModelInterface,
                             hardware_interface::EffortJointInterface,
                             franka_hw::FrankaStateInterface>
{
 public:
  // require for ROS
  bool init(hardware_interface::RobotHW* robot_hw,
            ros::NodeHandle& nh) override;
  void starting(const ros::Time&) override;
  void update(const ros::Time&, const ros::Duration& period) override;

 protected:
  // joint handles to send command
  std::shared_ptr<franka_hw::FrankaStateHandle> state_handle_;
  std::shared_ptr<franka_hw::FrankaModelHandle> model_handle_;
  std::vector<hardware_interface::JointHandle> joint_handles_;

  // controller
  std::unique_ptr<os_controller::OperationalSpaceController> controller_;

  // TODO subscriber to control command
  ros::Subscriber sub_command_;

  // TODO publish state

  // set gain service
  // bool setGain(franka_common_msgs::SetGainHybridControl::Request &req,
  //              franka_common_msgs::SetGainHybridControl::Response &res);
  // bool kSetGainRequestReceived;
  // set gain resolve
  // const double kUpdateGain = 0.99;
  // Matrix6d Kp_target_;
  // Matrix6d Kd_target_;
};