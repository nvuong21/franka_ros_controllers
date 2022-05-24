#pragma once

#include <controller_interface/multi_interface_controller.h>
#include <franka_cartesian_controller/rl_acceleration_based_controller.h>
// #include <franka_joint_position_controller/joint_position_controller.h>
#include <franka_hw/franka_model_interface.h>
#include <franka_hw/franka_state_interface.h>
#include <franka_hw/trigger_rate.h>
#include <geometry_msgs/Transform.h>
#include <hardware_interface/force_torque_sensor_interface.h>
#include <hardware_interface/joint_command_interface.h>
#include <hardware_interface/robot_hw.h>
#include <realtime_tools/realtime_box.h>
#include <realtime_tools/realtime_buffer.h>
#include <realtime_tools/realtime_publisher.h>
#include <ros/time.h>
#include <std_srvs/Trigger.h>
#include <std_msgs/Float64MultiArray.h>
#include <franka_cartesian_controller/RobotState.h>
#include <franka_cartesian_controller/RLPolicyCommand.h>
#include <franka_cartesian_controller/TrajectoryData.h>
#include <franka_cartesian_controller/JointAngles.h>
#include <franka_hw/franka_hw.h>
namespace franka_cartesian_controller
{
// Trajectory Generator:
// 
//
// input: desired eef position, orientation, velocity and force, u from RL
// matrix to define
//        which degree of freedom that perform motion control
// output: joint torque
class RLControlTrajectoryGenerator: public controller_interface::MultiInterfaceController<
                            franka_hw::FrankaModelInterface,
                            hardware_interface::EffortJointInterface,
                            franka_hw::FrankaStateInterface,
                            hardware_interface::ForceTorqueSensorInterface>
{
 public:

  bool init(hardware_interface::RobotHW* robot_hw, ros::NodeHandle& root_nh,
            ros::NodeHandle& controller_nh) override;
  void starting(const ros::Time&) override;
  void update(const ros::Time&, const ros::Duration& period) override;


 protected:

  ros::Subscriber sub_command_;
  realtime_tools::RealtimeBuffer<franka_cartesian_controller::RLPolicyCommand> rl_policy_command_buffer_;
  // realtime_tools::RealtimeBuffer<franka_cartesian_controller::JointAngles> initial_angle_buffer_;

  void rlcommandCB(const franka_cartesian_controller::RLPolicyCommandConstPtr &msg);

  // void initializingCB(const franka_cartesian_controller::JointAnglesConstPtr &msg);



  double msg_recieved_time_stamp_;
  double pre_msg_stamp_;
  int pre_discrete_time_stamp_;

 private:

  // joint handles to send command
  std::shared_ptr<franka_hw::FrankaStateHandle> state_handle_;
  std::shared_ptr<franka_hw::FrankaModelHandle> model_handle_;
  std::vector<hardware_interface::JointHandle> joint_handles_;
  // force torque sensor handle
  std::shared_ptr<hardware_interface::ForceTorqueSensorHandle>
      ft_sensor_handle_;

  franka_hw::TriggerRate publish_rate_;

  realtime_tools::RealtimePublisher<RobotState> robot_state_publisher_;
  realtime_tools::RealtimePublisher<TrajectoryData> trajectory_publisher_;

  std::shared_ptr<RLAccelerationBasedController> controller_;
  // std::shared_ptr<FrankaJointPositionController> joint_position_controller_;

  // 
  struct TimeData
  {
    TimeData() : time(0.0), period(0.0), uptime(0.0) {}

    ros::Time time;        ///< Time of last update cycle
    ros::Duration period;  ///< Period of last update cycle
    ros::Time uptime;      ///< Controller uptime. Set to zero at every restart.
  };


  realtime_tools::RealtimeBuffer<TimeData> time_data_;
  TimeData old_time_data_;
  
  void publish();


};
}