#include <franka_cartesian_controller/osc_ros_controller.h>
#include <pluginlib/class_list_macros.h>

bool OSCRosController::init(hardware_interface::RobotHW* robot_hw,
                            ros::NodeHandle& nh)
{
  // Read .yaml parameters
  std::string arm_id;
  if (!nh.getParam("arm_id", arm_id))
  {
    ROS_INFO("Could not read parameter arm_id, setting to panda");
    arm_id = "panda";
  }

  std::vector<std::string> joint_names;
  if (!nh.getParam("joint_names", joint_names))
  {
    ROS_ERROR("Could not read joint names");
    return false;
  }

  // setting initial gain
  std::vector<double> kp_std;
  double damping_ratio;
  if (!nh.getParam("gain/Kp", kp_std))
  {
    ROS_ERROR("Could not read stiffness value");
    return false;
  }
  if (!nh.getParam("gain/damping_ratio", damping_ratio))
  {
    ROS_INFO("Could not read damping ratio value, setting to default value 1");
    damping_ratio = 1.;
  }
  Vector6d kp = Vector6d::Map(kp_std.data());

  // // service
  // srv_set_gain_ =
  //     nh.advertiseService<franka_common_msgs::SetGainHybridControl::Request,
  //                         franka_common_msgs::SetGainHybridControl::Response>(
  //         "/hybrid_motion_force_controller/gain",
  //         boost::bind(&HybridMotionForceController::setGain, this, _1, _2));
  // NOTE need to check again
  // Kp_target_ = Kp_;
  // Kd_target_ = Kd_;

  // joint handles
  auto* effort_joint_interface =
      robot_hw->get<hardware_interface::EffortJointInterface>();
  if (effort_joint_interface == nullptr)
  {
    ROS_ERROR_STREAM("Error getting joint interface");
    return false;
  }
  for (size_t i = 0; i < 7; i++)
  {
    try
    {
      joint_handles_.push_back(
          effort_joint_interface->getHandle(joint_names[i]));
    }
    catch (hardware_interface::HardwareInterfaceException& ex)
    {
      ROS_ERROR_STREAM("Exception getting model handle: " << ex.what());
      return false;
    }
  }
  // state interface
  auto* state_interface = robot_hw->get<franka_hw::FrankaStateInterface>();
  if (state_interface == nullptr)
  {
    ROS_ERROR_STREAM("Error getting state interface");
    return false;
  }
  try
  {
    state_handle_ = std::make_shared<franka_hw::FrankaStateHandle>(
        state_interface->getHandle(arm_id + "_robot"));
  }
  catch (hardware_interface::HardwareInterfaceException& ex)
  {
    ROS_ERROR_STREAM("Exception getting state handle: " << ex.what());
    return false;
  }
  // model interface
  auto* model_interface = robot_hw->get<franka_hw::FrankaModelInterface>();
  if (model_interface == nullptr)
  {
    ROS_ERROR_STREAM("Error getting model interface");
    return false;
  }
  try
  {
    model_handle_ = std::make_shared<franka_hw::FrankaModelHandle>(
        model_interface->getHandle(arm_id + "_model"));
  }
  catch (hardware_interface::HardwareInterfaceException& ex)
  {
    ROS_ERROR_STREAM("Exception getting model handle: " << ex.what());
    return false;
  }

  // initialize controller
  controller_ = std::make_unique<os_controller::OperationalSpaceController>(
      state_handle_, model_handle_, kp, damping_ratio);
  return true;
}

void OSCRosController::starting(const ros::Time&) { controller_->start(); }

void OSCRosController::update(const ros::Time&, const ros::Duration& period)
{
  // calculate command

  //
}

// PLUGINLIB_EXPORT_CLASS(OSCRosController,
//                        controller_interface::ControllerBase)
