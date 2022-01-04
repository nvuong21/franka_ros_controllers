#include <franka_joint_position_controller/joint_position_controller.h>
#include <controller_interface/controller_base.h>
#include <pluginlib/class_list_macros.hpp>

bool FrankaJointPositionController::init(hardware_interface::RobotHW *robot_hw,
                                         ros::NodeHandle &nh)
{
  position_joint_interface_ =
      robot_hw->get<hardware_interface::PositionJointInterface>();
  if (position_joint_interface_ == nullptr)
    return false;

  std::vector<std::string> joint_names;
  if (!nh.getParam("joint_names", joint_names))
    return false;

  if (joint_names.size() != 7)
  {
    ROS_ERROR_STREAM(
        "JointPositionExampleController: Wrong number of joint names, got "
        << joint_names.size() << " instead of 7 names!");
    return false;
  }
  position_joint_handles_.resize(7);
  for (size_t i = 0; i < 7; ++i)
  {
    try
    {
      position_joint_handles_[i] =
          position_joint_interface_->getHandle(joint_names[i]);
    }
    catch (const hardware_interface::HardwareInterfaceException &e)
    {
      ROS_ERROR_STREAM(
          "JointPositionExampleController: Exception getting joint handles: "
          << e.what());
      return false;
    }
  }

  // Start command subscriber
  sub_command_ = nh.subscribe<std_msgs::Float64MultiArray>(
      "command", 1, &FrankaJointPositionController::commandCB, this);
  // srv_command_ =
  //     n.advertiseService<franka_common_msgs::JointPositionCommand::Request,
  //                        franka_common_msgs::JointPositionCommand::Response>(
  //         "command",
  //         boost::bind(&JointP2PController::executeCommand, this, _1, _2));

  // Init motion generator
  trajectory_generator_ = std::make_unique<Joint7DOFTrajectoryGenerator>();
  return true;
}

void FrankaJointPositionController::starting(const ros::Time &)
{
  std::vector<double> q0;
  q0.resize(7);
  for (size_t i = 0; i < 7; i++)
  {
    q0[i] = position_joint_handles_[i].getPosition();
  }
  joint_target_buffer_.writeFromNonRT(q0);

  Vector7d target(Vector7d::Map(q0.data()));
  trajectory_generator_->configure(target);

  kCommandReceive = false;
  kMotionFinished = false;
  ROS_INFO("Started JointPositionController");
}

void FrankaJointPositionController::update(const ros::Time &,
                                           const ros::Duration &period)
{
  // read joint command
  std::vector<double> &joint_target_vector = *joint_target_buffer_.readFromRT();
  Vector7d joint_target(Vector7d::Map(joint_target_vector.data()));
  // NOTE: may be no need motion_finished_ condition
  // because it's checked in the MotionGenerator class
  if (kMotionFinished)
  {
    trajectory_generator_->configure(joint_target, max_velocity_scale_,
                                     max_acceleration_scale_);
    kMotionFinished = false;
  }
  // get current joint position
  Vector7d q;
  for (size_t i = 0; i < 7; i++)
  {
    q(i) = position_joint_handles_[i].getPosition();
  }
  // update desired joint position
  Vector7d joint_command;
  kMotionFinished =
      trajectory_generator_->update(joint_command, q, period.toSec());
  for (size_t i = 0; i < 7; i++)
  {
    position_joint_handles_[i].setCommand(joint_command(i));
  }
}
PLUGINLIB_EXPORT_CLASS(FrankaJointPositionController,
                       controller_interface::ControllerBase)
