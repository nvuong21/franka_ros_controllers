/**
 * @file controller_tune.h
 * @brief this controller is used to tune the gains of the operational space
 * controller. It will move along specific axes and move along that axis until
 * contact. After that the stiffness and damping parameters are obatained
 *
 */

#pragma once
#include <behaviortree_cpp_v3/loggers/bt_cout_logger.h>
#include <controller_interface/multi_interface_controller.h>
#include <dynamic_reconfigure/server.h>
#include <franka_cartesian_controller/OSCControllerState.h>
#include <franka_cartesian_controller/TuningImpedanceConfig.h>
#include <franka_cartesian_controller/motion_primitives.h>
#include <franka_cartesian_controller/operational_space_controller.h>
#include <franka_hw/franka_model_interface.h>
#include <franka_hw/franka_state_interface.h>
#include <franka_hw/trigger_rate.h>
#include <hardware_interface/force_torque_sensor_interface.h>
#include <hardware_interface/joint_command_interface.h>
#include <realtime_tools/realtime_publisher.h>

#include "behaviortree_cpp_v3/bt_factory.h"
#include "behaviortree_cpp_v3/decorator_node.h"

using namespace BT;

namespace BT
{
template <>
inline Vector3d convertFromString(StringView str)
{
  // real numbers separated by semicolons
  auto parts = splitString(str, ' ');
  if (parts.size() != 3)
  {
    throw RuntimeError("invalid input)");
  }
  else
  {
    Vector3d output;
    output(0) = convertFromString<double>(parts[0]);
    output(1) = convertFromString<double>(parts[1]);
    output(2) = convertFromString<double>(parts[2]);
    return output;
  }
}

template <>
inline Quaterniond convertFromString(StringView str)
{
  // real numbers separated by semicolons
  auto parts = splitString(str, ' ');
  if (parts.size() != 4)
  {
    throw RuntimeError("invalid input)");
  }
  else
  {
    Quaterniond output;
    output.w() = convertFromString<double>(parts[0]);
    output.x() = convertFromString<double>(parts[1]);
    output.y() = convertFromString<double>(parts[2]);
    output.z() = convertFromString<double>(parts[3]);
    return output;
  }
}

// delay node: if the child return success, then it will wait for 1 step before
// return success it will not tick the child at the latter step
class OneStepDelayNode : public DecoratorNode
{
 public:
  OneStepDelayNode(const std::string& name);

  virtual ~OneStepDelayNode() override = default;

 private:
  virtual BT::NodeStatus tick() override;
  int _step;
};
}  // namespace BT

namespace franka_cartesian_controller
{
class TuningImpedance : public controller_interface::MultiInterfaceController<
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
  void moveToDefault();
  void resetOperation();
  void moveToPreTunePosition();
  void moveToContact();
  // BehaviorTree nodes
  NodeStatus btSetRequest(TreeNode& self);
  NodeStatus btIsMotionRunning();
  NodeStatus btInitializeMoveToPose(TreeNode& self);
  NodeStatus btIsDoneMoveToPose();
  NodeStatus btStepMoveToPose();
  NodeStatus btInitializeMoveToContact(TreeNode& self);
  NodeStatus btStepMoveToContact();
  NodeStatus btIsDoneMoveToContact();
  NodeStatus btNeedReset();
  NodeStatus btCheckTuneX();
  NodeStatus btCheckTuneY();
  NodeStatus btCheckTuneZ();
  NodeStatus btCheckDefault();
  NodeStatus btCheckRequestChange(TreeNode& self);
  NodeStatus btResetOffsetForce();
  NodeStatus btStartErrorLogging();

  // joint handles to send command
  std::shared_ptr<franka_hw::FrankaStateHandle> state_handle_;
  std::shared_ptr<franka_hw::FrankaModelHandle> model_handle_;
  std::vector<hardware_interface::JointHandle> joint_handles_;

  // force torque sensor handle
  std::shared_ptr<hardware_interface::ForceTorqueSensorHandle>
      ft_sensor_handle_;

  // controller
  std::shared_ptr<os_controller::OperationalSpaceController> controller_;

  // motion primitives
  std::shared_ptr<motion_primitive::MoveToPose> move_to_pose_motion_;
  std::shared_ptr<motion_primitive::MoveToContact> move_to_contact_motion_;
  bool isMotionFinished_;

  // publihser
  realtime_tools::RealtimePublisher<OSCControllerState>
      controller_state_publisher_;
  franka_hw::TriggerRate pub_rate_;

  // dynamic reconfigure
  std::unique_ptr<dynamic_reconfigure::Server<
      franka_cartesian_controller::TuningImpedanceConfig>>
      dynamic_server_tuning_params_;
  ros::NodeHandle dynamic_reconfigure_node_;
  void tuningParamCallback(
      franka_cartesian_controller::TuningImpedanceConfig& config,
      uint32_t level);
  int server_request_;  // 0: default, hole at default position, 1:
                        // tune x axis, 2: tune y axis, 3: tune z axis
  int active_request_;
  Vector3d server_kP_linear_;
  // position for starting tuning
  // Vector3d position_default_;
  // const Quaterniond quat_default_ = Quaterniond(0, 1.0, 0, 0);
  // Vector3d position_x_;
  // Vector3d position_y_;
  // Vector3d position_z_;
  // Vector3d position_pos_x_;
  // Vector3d position_pos_y_;
  double reset_height_;

  // controller states flow
  // bool isTuneX_;
  // bool isTuneY_;
  // bool isTuneZ_;
  // bool isReset_;
  // bool isMoveTunePosition_;
  // bool isContact_;
  // bool initMotion_;

  double elapsed_time_;
  // behavior tree
  BehaviorTreeFactory factory_;
  Tree bt_;
  std::string bt_path_;
  Vector7d tau_cmd_;
  double step_length_;  // incremental time
  std::unique_ptr<StdCoutLogger> logger_;

  // error logging
  bool errorLogging_;
  FixedSizeContainer<Vector3d> pos_error_buffer_;
  FixedSizeContainer<Vector3d> force_buffer_;
  const int buffer_size_ = 50;
};
}  // namespace franka_cartesian_controller