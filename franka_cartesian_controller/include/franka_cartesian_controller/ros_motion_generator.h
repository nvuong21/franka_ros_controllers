#pragma once

#include <controller_interface/multi_interface_controller.h>
#include <franka_cartesian_controller/EndEffectorStateStamped.h>
#include <franka_cartesian_controller/MotionGeneratorCommand.h>
#include <franka_cartesian_controller/OSCControllerState.h>
#include <franka_cartesian_controller/MotionPrimitiveInfo.h>
#include <franka_cartesian_controller/motion_primitives.h>
#include <franka_cartesian_controller/operational_space_controller.h>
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

namespace franka_cartesian_controller
{
// publisher
//
// - /motion_generator/controller_state, OSCControllerState
// - /motion_generator/eef_state_task, EndEffectorStateStamped
//
// services
//
// - /motion_generator/run_motion_primitive, MotionGeneratorCommand
// - /motion_generator/reset_controller, std_srvs::Trigger
// - /motion_generator/reset_offset_force, std_srvs::Trigger
class MotionGenerator : public controller_interface::MultiInterfaceController<
                            franka_hw::FrankaModelInterface,
                            hardware_interface::EffortJointInterface,
                            franka_hw::FrankaStateInterface,
                            hardware_interface::ForceTorqueSensorInterface>
{
 public:
  // require for ROS
  bool init(hardware_interface::RobotHW *robot_hw,
            ros::NodeHandle &root_nh,
            ros::NodeHandle &controller_nh) override;
  void starting(const ros::Time &) override;
  void update(const ros::Time &, const ros::Duration &period) override;

 private:
  struct TimeData
  {
    TimeData() : time(0.0), period(0.0), uptime(0.0) {}

    ros::Time time;        ///< Time of last update cycle
    ros::Duration period;  ///< Period of last update cycle
    ros::Time uptime;      ///< Controller uptime. Set to zero at every restart.
  };

  using MotionPrimitivePtr =
      std::shared_ptr<motion_primitive::MotionPrimitiveBase>;
  using MotionPrimitiveBox = realtime_tools::RealtimeBox<MotionPrimitivePtr>;
  using MotionPrimitiveStatus = motion_primitive::MotionPrimitiveStatus;
  using RunMotionPrimitiveRequest = MotionGeneratorCommand::Request;
  using RunMotionPrimitiveResponse = MotionGeneratorCommand::Response;

  // joint handles to send command
  std::shared_ptr<franka_hw::FrankaStateHandle> state_handle_;
  std::shared_ptr<franka_hw::FrankaModelHandle> model_handle_;
  std::vector<hardware_interface::JointHandle> joint_handles_;
  // force torque sensor handle
  std::shared_ptr<hardware_interface::ForceTorqueSensorHandle>
      ft_sensor_handle_;

  // controller
  std::shared_ptr<OperationalSpaceController> controller_;

  // motion primitive
  MotionPrimitiveStatus motion_primitive_status_;

  /**
   * Thread-safe container with a smart pointer to motion primitive (MP)
   * currently being executed. Can be either a hold motion primitive or
   * a MP received from a ROS message.
   *
   * We store the hold MP in a separate class member because the \p
   * starting(time) method must be realtime-safe
   */
  MotionPrimitiveBox curr_motion_box_;
  MotionPrimitivePtr curr_motion_ptr_;
  MotionPrimitivePtr hold_motion_ptr_;  ///< Last hold trajectory values.

  realtime_tools::RealtimeBuffer<TimeData> time_data_;
  TimeData old_time_data_;
  // publish rate
  franka_hw::TriggerRate publish_rate_;

  // TODO state publish
  realtime_tools::RealtimePublisher<OSCControllerState>
      controller_state_publisher_;
  // end-effector in task frame
  realtime_tools::RealtimePublisher<EndEffectorStateStamped>
      eef_task_publisher_;
  // motion primitive infor
  realtime_tools::RealtimePublisher<MotionPrimitiveInfo>
      mp_status_publisher_;

  // service for motion primitive command (including gain scheduling)
  ros::ServiceServer run_motion_primitive_service_;
  bool runMotionPrimitive(RunMotionPrimitiveRequest &req,
                          RunMotionPrimitiveResponse &res);

  // service to reset controller
  ros::ServiceServer reset_controller_service_;
  bool resetController(std_srvs::TriggerRequest &req,
                       std_srvs::TriggerResponse &res);

  // service to reset offset force
  ros::ServiceServer reset_offset_force_service_;
  bool resetOffsetForce(std_srvs::TriggerRequest &req,
                        std_srvs::TriggerResponse &res)
  {
    ROS_DEBUG("MotionGenerator: receive resetOffsetForce request");
    controller_->resetOffsetForce();
    return true;
  }

  // service to set reference joint for nullspace control
  ros::ServiceServer set_reference_joint_service_;
  bool setReferenceJointNullspace(std_srvs::TriggerRequest &req,
                                  std_srvs::TriggerResponse &res)
  {
    ROS_DEBUG("MotionGenerator: receive setReferenceJointNullspace request");
    controller_->setReferenceJointNullspace();
    return true;
  }

  void setHoldMotionPrimitive();
  void publish();
};
}  // namespace franka_cartesian_controller