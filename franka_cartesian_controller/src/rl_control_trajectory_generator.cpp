#include <franka_cartesian_controller/impedance_controller.h>
#include <franka_cartesian_controller/pseudo_inversion.h>
#include <pluginlib/class_list_macros.h>
 
bool RLControlTrajectoryGenerator::init(hardware_interface::RobotHW* robot_hw,
                           ros::NodeHandle& root_nh,
                           ros::NodeHandle& controller_nh)
{
  // Read .yaml parameters
  std::string arm_id;
  if (!controller_nh.getParam("arm_id", arm_id))
  {
    ROS_INFO("Could not read parameter arm_id, setting to panda");
    arm_id = "panda";
  }

  std::vector<std::string> joint_names;
  if (!controller_nh.getParam("joint_names", joint_names))
  {
    ROS_ERROR("Could not read joint names");
    return false;
  }

  // default controller gain
  Vector6d kp, kd, kf;
  if (!controller_nh.getParam("gain/kp", kp))
  {
    ROS_ERROR("Could not read kp");
    return false;
  }
  if (!controller_nh.getParam("gain/kd", kd))
  {
    ROS_ERROR("Could not read kd");
    return false;
  }
  if (!controller_nh.getParam("gain/kf", kf))
  {
    ROS_ERROR("Could not read kf");
    return false;
  }


  // publish rate
  double rate;
  if (!controller_nh.getParam("publish_rate", rate))
  {
    ROS_INFO("Could not read publish rate, setting to default 500Hz");
    rate = 500;
  }
  publish_rate_ = franka_hw::TriggerRate(rate);

  // joint handles
  auto* effort_joint_interface = robot_hw->get<hardware_interface::EffortJointInterface>();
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

  // force torque sensor interface
  bool hasFtSensor = false;
  // get force torque sensor name
  std::string ft_sensor_name = "raw";
  if (!root_nh.getParam("/franka_control/force_torque_sensor/topic",
                        ft_sensor_name))
  {
    ROS_INFO_STREAM(
        "Can't find ft sensor name, setting to default: " << ft_sensor_name);
  }
  auto* ft_sensor_interface =
      robot_hw->get<hardware_interface::ForceTorqueSensorInterface>();
  try
  {
    ft_sensor_handle_ =
        std::make_shared<hardware_interface::ForceTorqueSensorHandle>(
            ft_sensor_interface->getHandle(ft_sensor_name));
    hasFtSensor = true;
  }
  catch (hardware_interface::HardwareInterfaceException& ex)
  {
    ROS_WARN_STREAM("Exception getting model handle: " << ex.what());
  }


  // robot state publisher
  robot_state_publisher_.init(controller_nh, "robot_state", 1);
  // subscriber
  sub_command_ = controller_nh.subscribe<std_msgs::Float64MultiArray>(
      "policy_command", 1, &RLAccelerationBasedController::commandCB, this);


  // initialize controller
  if (hasFtSensor)
  {
    controller_ = std::make_shared<RLAccelerationBasedController>(state_handle_, model_handle_, ft_sensor_handle_, kp, kd, kf);
  }
  else
  {
    controller_ = std::make_shared<RLAccelerationBasedController>(state_handle_, model_handle_, kp, kd, kf);
  }


  return true;
}






void RLControlTrajectoryGenerator::starting(const ros::Time& time)
{
  // update time data
  TimeData time_data;
  time_data.time = time;
  time_data.uptime = ros::Time(0.0);
  time_data_.initRT(time_data);
  // initialize controller
  controller_->start();
}



void RLControlTrajectoryGenerator::update(const ros::Time& time, const ros::Duration& period)
{
  old_time_data_ = *(time_data_.readFromRT());

  // update time data
  TimeData time_data;
  time_data.time = time;      // Cache current time
  time_data.period = period;  // Cache current control period
  time_data.uptime =
      old_time_data_.uptime + period;  // Update controller uptime
  time_data_.writeFromNonRT(time_data);


  // Read policy command and forward the controller.

  auto& command_msg = rl_policy_command_buffer_.readFromRT();

  Vector7d tau_cmd = controller_.updateAndForward(command_msg.pd, 
                                        command_msg.qd, 
                                        command_msg.vd,
                                        command_msg.fd, 
                                        command_msg.u_rl);

  // write to hardware
  for (size_t i = 0; i < 7; i++)
  {
    joint_handles_[i].setCommand(tau_cmd(i));
  }

  // publish state
  publish();

  ROS_DEBUG_STREAM_THROTTLE(
      1, "Cycle time " << (ros::Time::now() - time_data.time).toSec() * 1000);
  ROS_DEBUG_STREAM_THROTTLE(1, "Period " << period.toSec());
}


void RLControlTrajectoryGenerator::publish()
{
  if (robot_state_publisher_.trylock())
  {
    auto& msg = robot_state_publisher_.msg_;
    msg.header.stamp = time_data_.readFromNonRT()->time;
    msg.uptime = time_data_.readFromRT()->uptime.toSec();

    auto current_state = controller_.updateState();   
    msg.position = current_state.position;
    msg.quaternion = current_state.quaternion;
    msg.euler_angles = current_state.euler_angles;
    msg.velocity = current_state.velocity;
    msg.force = current_state.force; 

    robot_state_publisher_.unlockAndPublish();
 
  }

}


void reset_controller(const std_msgs::Float64MultiArrayConstPtr &msg)
{
  start_recieveing = True;
  
}


PLUGINLIB_EXPORT_CLASS(franka_cartesian_controller::RLAccelerationBasedController,
                       controller_interface::ControllerBase)
