#include <franka_cartesian_controller/gain_tuner.h>
#include <pluginlib/class_list_macros.h>

namespace franka_cartesian_controller
{
bool GainTuner::init(hardware_interface::RobotHW* robot_hw,
                     ros::NodeHandle& root_nh, ros::NodeHandle& controller_nh)
{
}

void GainTuner::starting(const ros::Time&) {}

void GainTuner::update(const ros::Time&, const ros::Duration& period) {}

}  // namespace franka_cartesian_controller

PLUGINLIB_EXPORT_CLASS(franka_cartesian_controller::GainTuner,
                       controller_interface::ControllerBase)
