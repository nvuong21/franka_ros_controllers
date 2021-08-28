#pragma once

#include <controller_interface/multi_interface_controller.h>
#include <franka_joint_position_controller/trajectory_generator.h>
#include <hardware_interface/joint_command_interface.h>
#include <hardware_interface/robot_hw.h>
#include <realtime_tools/realtime_buffer.h>
#include <std_msgs/Float64MultiArray.h>

#include "common.h"

class FrankaJointPositionController
    : public controller_interface::MultiInterfaceController<
          hardware_interface::PositionJointInterface>
{
 public:
  bool init(hardware_interface::RobotHW *robot_hw,
            ros::NodeHandle &nh) override;
  void starting(const ros::Time &) override;
  void update(const ros::Time &, const ros::Duration &period) override;

 protected:
  hardware_interface::PositionJointInterface *position_joint_interface_;
  std::vector<hardware_interface::JointHandle> position_joint_handles_;
  // ros::ServiceServer srv_command_;
  ros::Subscriber sub_command_;
  // bool executeCommand(franka_common_msgs::JointPositionCommand::Request &req,
  //                     franka_common_msgs::JointPositionCommand::Response
  //                     &res);
  realtime_tools::RealtimeBuffer<std::vector<double>> joint_target_buffer_;
  // NOTE now only support constant velocity and acceleration
  const double max_velocity_scale_{0.3};
  const double max_acceleration_scale_{0.3};
  bool kMotionFinished;
  bool kCommandReceive;

  // motion_gen
  std::unique_ptr<Joint7DOFTrajectoryGenerator> trajectory_generator_;
  // callback
  void commandCB(const std_msgs::Float64MultiArrayConstPtr &msg)
  {
    if (msg->data.size() != 7)
    {
      ROS_ERROR_STREAM("Dimension of command ("
                       << msg->data.size()
                       << ") does not match number of joints (" << 7
                       << ")! Not executing!");
      return;
    }
    joint_target_buffer_.writeFromNonRT(msg->data);
  }

};