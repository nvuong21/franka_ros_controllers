#include <controller_interface/multi_interface_controller.h>
#include <dynamic_reconfigure/server.h>
#include <franka_cartesian_controller/TuningControllerConfig.h>
#include <franka_cartesian_controller/motion_primitives.h>
#include <franka_cartesian_controller/operational_space_controller.h>
#include <franka_hw/franka_model_interface.h>
#include <franka_hw/franka_state_interface.h>
#include <hardware_interface/force_torque_sensor_interface.h>
#include <hardware_interface/joint_command_interface.h>

namespace franka_cartesian_controller
{
class GainTuner : public controller_interface::MultiInterfaceController<
                      franka_hw::FrankaModelInterface,
                      hardware_interface::EffortJointInterface,
                      franka_hw::FrankaStateInterface,
                      hardware_interface::ForceTorqueSensorInterface>
{
 public:
  // require for ROS
  bool init(hardware_interface::RobotHW* robot_hw, ros::NodeHandle& root_nh,
            ros::NodeHandle& controller_nh) override;
  void starting(const ros::Time&) override;
  void update(const ros::Time&, const ros::Duration& period) override;

 private:
};
}  // namespace franka_cartesian_controller