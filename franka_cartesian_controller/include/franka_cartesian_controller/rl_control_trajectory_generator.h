
#include <controller_interface/multi_interface_controller.h>
#include <franka_cartesian_controller/rl_acceleration_based_controller.h>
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
  realtime_tools::RealtimeBuffer<std::vector<double>> rl_policy_command_buffer_;

  void commandCB(const std_msgs::Float64MultiArrayConstPtr &msg)
  {
    // if (msg->data.size() != 16)
    // {
    //   ROS_ERROR_STREAM("Dimension of command ("
    //                    << msg->data.size()
    //                    << ") does not match desired_location(3) + desired_rotation(4)+desired_force(6)+u_rl(3) = " << 7
    //                    << "! Not executing!");
    //   return;
    // }
    rl_policy_command_buffer_.writeFromNonRT(msg->data);
    
    if (recieve_time.uptime - previous_receive_time>0.002):
    {
      ROS_DEBUG("RLControlTrajectory_generator: control frequency is less than 500 Hz.");
    }
  }

  void reset_controller(const std_msgs::Float64MultiArrayConstPtr &msg);

 private:

  std::vector<hardware_interface::JointHandle> joint_handles_;

  franka_hw::TriggerRate publish_rate_;

  realtime_tools::RealtimePublisher<RobotState> robot_state_publisher_;

  std::shared_ptr<RLAccelerationBasedController> controller_;

  // To create Robot state message. 
  Vector3d position;
  Quaterniond quaternion;
  Vector3d euler_angles;  // yaw, pitch, roll euler angles
  Vector6d velocity;
  Vector6d force;

  TimeData recieve_time;
  float64 previous_receive_time;
  bool start_recieveing = False;

};