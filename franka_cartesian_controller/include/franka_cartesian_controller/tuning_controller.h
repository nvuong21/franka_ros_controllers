/**
 * @file controller_tune.h
 * @brief this controller is used to tune the gains of the operational space
 * controller. It will move along specific axes and move along that axis until
 * contact. After that the stiffness and damping parameters are obatained
 *
 */

#pragma once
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
class TuningController : public controller_interface::MultiInterfaceController<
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

  // dynamic reconfigure
  std::unique_ptr<dynamic_reconfigure::Server<
      franka_cartesian_controller::TuningControllerConfig>>
      dynamic_server_tuning_params_;
  ros::NodeHandle dynamic_reconfigure_node_;
  void tuningParamCallback(
      franka_cartesian_controller::TuningControllerConfig& config,
      uint32_t level);
  int server_operation_type_;  // 0: default, hole at default position, 1:
                               // tune x axis, 2: tune y axis, 3: tune z axis
  int active_operation_type_;
  Vector3d server_kP_linear_;
  // position for starting tuning
  Vector3d position_default_;
  const Quaterniond quat_default_ = Quaterniond(0, 1.0, 0, 0);
  Vector3d position_neg_x_;
  Vector3d position_neg_y_;
  Vector3d position_neg_z_;
  Vector3d position_pos_x_;
  Vector3d position_pos_y_;

  // controller states flow
  bool isTuneX_;
  bool isTuneY_;
  bool isTuneZ_;
  bool isReset_;
  bool isMoveTunePosition_;
  bool isContact_;
  bool initMotion_;
};
}  // namespace franka_cartesian_controller