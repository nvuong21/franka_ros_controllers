#include <franka_cartesian_controller/rl_acceleration_based_controller.h>
#include <franka_cartesian_controller/rl_control_trajectory_generator.h>
#include <pluginlib/class_list_macros.h>


 
namespace franka_cartesian_controller
{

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
  std::vector<double> kp, kd, kf;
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
  trajectory_publisher_.init(controller_nh, "trajectory_data", 1);
  // subscriber
  sub_command_ = controller_nh.subscribe<franka_cartesian_controller::RLPolicyCommand>(
      "policy_command", 1, &RLControlTrajectoryGenerator::rlcommandCB, this);


  // initialize controller
  Vector6d Kp = Vector6d::Map(kp.data());
  Vector6d Kd = Vector6d::Map(kd.data());
  Vector6d Kf = Vector6d::Map(kf.data());
  if (hasFtSensor)
  {
    controller_ = std::make_shared<RLAccelerationBasedController>(state_handle_, model_handle_, ft_sensor_handle_, Kp, Kd, Kf);
  }
  else
  {
    controller_ = std::make_shared<RLAccelerationBasedController>(state_handle_, model_handle_, Kp, Kd, Kf);
  }


  // // initialize joint position controller 
  // joint_position_controller_.init();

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
  controller_->updateState();

  RLPolicyCommand cmd;
  controller_->getPositionFeedback(cmd.pd);
  controller_->getOrientationFeedback(cmd.qd);
  cmd.fd.resize(6);
  std::fill(cmd.fd.begin(), cmd.fd.end(), 0);
  cmd.vd.resize(6);
  std::fill(cmd.vd.begin(), cmd.vd.end(), 0);
  cmd.u_rl.resize(3);
  std::fill(cmd.u_rl.begin(), cmd.u_rl.end(), 0);
  cmd.Kp_rt.resize(3);
  std::fill(cmd.Kp_rt.begin(), cmd.Kp_rt.end(), 20);
  cmd.Kd_rt.resize(3);
  std::fill(cmd.Kp_rt.begin(), cmd.Kp_rt.end(), 20);
  cmd.Kf_rt.resize(3);
  std::fill(cmd.Kp_rt.begin(), cmd.Kp_rt.end(), 0);  

  rl_policy_command_buffer_.writeFromNonRT(cmd);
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


  franka_cartesian_controller::RLPolicyCommand command_msg = *(rl_policy_command_buffer_.readFromRT());

  // ROS_DEBUG_STREAM_THROTTLE(1., "command_msg: "<<command_msg);

  Vector3d pd = Vector3d::Map(command_msg.pd.data());
  Quaterniond qd;
  qd.w() = command_msg.qd[0];
  qd.x() = command_msg.qd[1];
  qd.y() = command_msg.qd[2];
  qd.z() = command_msg.qd[3];
  Vector6d vd = Vector6d::Map(command_msg.vd.data());
  Vector6d fd = Vector6d::Map(command_msg.fd.data());
  Vector3d u_rl = Vector3d::Map(command_msg.u_rl.data());
  Vector3d Kp_rt = Vector3d::Map(command_msg.Kp_rt.data());
  Vector3d Kd_rt = Vector3d::Map(command_msg.Kd_rt.data());
  Vector3d Kf_rt = Vector3d::Map(command_msg.Kf_rt.data());
  Vector7d tau_cmd = controller_->updateAndForward(pd, qd, vd,fd, u_rl, Kp_rt, Kd_rt, Kf_rt);


  
  ROS_DEBUG_STREAM_THROTTLE(1., "torque: "<<tau_cmd);
  // write to hardware
  for (size_t i = 0; i < 7; i++)
  {
    joint_handles_[i].setCommand(tau_cmd(i));
  }



  // publish state --------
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

    controller_->getPositionFeedback(msg.position);
    controller_->getOrientationFeedback(msg.quaternion);
    controller_->getEulerAnglesFeedback(msg.euler_angles);
    controller_->getVelocityFeedback(msg.velocity);
    controller_->getForceFeedback(msg.force);

    robot_state_publisher_.unlockAndPublish();
 
  }

  if (trajectory_publisher_.trylock())
  {
    auto& traj_msg = trajectory_publisher_.msg_;
    traj_msg.header.stamp = time_data_.readFromNonRT()->time;
    traj_msg.uptime = time_data_.readFromRT()->uptime.toSec();

    controller_->getPositionFeedback(traj_msg.position);
    controller_->getOrientationFeedback(traj_msg.quaternion);
    controller_->getEulerAnglesFeedback(traj_msg.euler_angles);
    controller_->getVelocityFeedback(traj_msg.velocity);
    controller_->getForceFeedback(traj_msg.force);
    controller_->getJointPositionFeedback(traj_msg.q);
    controller_->getJointVelocityRawFeedback(traj_msg.dq_raw);
    controller_->getJointVelocityFeedback(traj_msg.dq);
    controller_->getForceRawFeedback(traj_msg.force_raw);
    controller_->getCurrentTorqueCommand(traj_msg.torque_command);
    controller_->getCurrentTorqueSensor(traj_msg.torque_sensor);
    controller_->getUForce(traj_msg.u_force);
    controller_->getaPos(traj_msg.a_pos);
    controller_->getaRot(traj_msg.a_rot);
    trajectory_publisher_.unlockAndPublish();    
  }

}

void RLControlTrajectoryGenerator::rlcommandCB(const franka_cartesian_controller::RLPolicyCommandConstPtr &msg)
{
  rl_policy_command_buffer_.writeFromNonRT(*msg);

  float discrete_time = msg->discrete_time;
  // ROS_DEBUG_STREAM_THROTTLE(1., "discrete_time: "<<discrete_time);

}







}
PLUGINLIB_EXPORT_CLASS(franka_cartesian_controller::RLControlTrajectoryGenerator,
                       controller_interface::ControllerBase)
