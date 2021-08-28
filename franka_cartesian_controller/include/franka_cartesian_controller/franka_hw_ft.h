/**
 * @file franka_hw_ft.cpp
 * @brief add hardware_interface::force_torque_sensor_interface
 *
 */

#include <franka_hw/franka_hw.h>
#include <geometry_msgs/WrenchStamped.h>
#include <hardware_interface/force_torque_sensor_interface.h>
#include <netft_control/netft_rdt_driver.h>

#include <iostream>
namespace franka_hw
{
class FrankaHWForceTorqueSensor : public FrankaHW
{
 public:
  FrankaHWForceTorqueSensor() : FrankaHW()
  {
    // Set initial values
    force_[0] = 0;
    force_[1] = 0;
    force_[2] = 0;
    torque_[0] = 0;
    torque_[1] = 0;
    torque_[2] = 0;
  }

  virtual ~FrankaHWForceTorqueSensor() {}
  // virtual bool initParameters(ros::NodeHandle& root_nh,
  //                   ros::NodeHandle& robot_hw_nh) override;
  virtual void initROSInterfaces(ros::NodeHandle& robot_hw_nh) override
  {
    FrankaHW::initROSInterfaces(robot_hw_nh);

    setupForceTorqueSensorInterface(robot_hw_nh);
  }

  // virtual void update(const franka::RobotState& robot_state) override
  // {
  //   FrankaHW::update(robot_state);
  //   // update force torque
  //   // geometry_msgs::WrenchStamped data;
  //   // netft_->getData(data);
  //   // force_[0] = data.wrench.force.x;
  //   // force_[1] = data.wrench.force.y;
  //   // force_[2] = data.wrench.force.z;
  //   // torque_[0] = data.wrench.torque.x;
  //   // torque_[1] = data.wrench.torque.y;
  //   // torque_[2] = data.wrench.torque.z;
  // }
  virtual void update(const franka::RobotState& robot_state,
                      const geometry_msgs::WrenchStamped& data)
  {
    FrankaHW::update(robot_state);
    // update force torque
    update(data);
  }
  virtual void update(const geometry_msgs::WrenchStamped& data)
  {
    std::lock_guard<std::mutex> ros_lock(ft_mutex_);
    force_[0] = data.wrench.force.x;
    force_[1] = data.wrench.force.y;
    force_[2] = data.wrench.force.z;
    torque_[0] = data.wrench.torque.x;
    torque_[1] = data.wrench.torque.y;
    torque_[2] = data.wrench.torque.z;
  }

  std::shared_ptr<netft_rdt_driver::NetFTRDTDriver> netft() { return netft_; }

 protected:
  virtual void setupForceTorqueSensorInterface(ros::NodeHandle& robot_hw_nh)
  {
    // Load configuration parameters
    double rate;
    std::string frame_id, ip_address, topic;
    std::string DEFAULT_IP_ADDRESS = "192.168.0.11";
    robot_hw_nh.param("force_torque_sensor/ip", ip_address,
                      std::string(DEFAULT_IP_ADDRESS));
    if (!robot_hw_nh.hasParam("force_torque_sensor/ip"))
      ROS_WARN_STREAM(
          "Parameter [~ip] not found, using default: " << ip_address);
    robot_hw_nh.param("force_torque_sensor/rate", rate, 125.0);
    if (!robot_hw_nh.hasParam("force_torque_sensor/rate"))
      ROS_WARN("Parameter [~rate] not found, using default: %.2f", rate);
    robot_hw_nh.param(std::string("force_torque_sensor/topic"), topic,
                      std::string("raw"));
    if (!robot_hw_nh.hasParam("force_torque_sensor/topic"))
      ROS_WARN_STREAM("Parameter [~topic] not found, using default: " << topic);
    robot_hw_nh.param(std::string("force_torque_sensor/frame_id"), frame_id,
                      std::string("base_link"));
    if (!robot_hw_nh.hasParam("force_torque_sensor/frame_id"))
      ROS_WARN_STREAM(
          "Parameter [~frame_id] not found, using default: " << frame_id);

    hardware_interface::ForceTorqueSensorHandle ft_sensor_handle(
        topic, frame_id, force_, torque_);
    force_torque_sensor_interface_.registerHandle(ft_sensor_handle);
    registerInterface(&force_torque_sensor_interface_);
    ROS_INFO_NAMED("netft_ros_driver", "Loaded netft_ros_driver.");

    try
    {
      netft_.reset(new netft_rdt_driver::NetFTRDTDriver(ip_address));
    }
    catch (...)
    {
      ROS_ERROR(
          "Failed to connect to netft with IP address: %s. Please DOUBLE CHECK "
          "the connection with the sensor",
          ip_address.c_str());
      return;
    }
  }

  hardware_interface::ForceTorqueSensorInterface
      force_torque_sensor_interface_{};

  // NetFT
  std::shared_ptr<netft_rdt_driver::NetFTRDTDriver> netft_;
  // Data is read from / written to these internal variables
  std::mutex ft_mutex_;
  double force_[3];
  double torque_[3];
};
}  // namespace franka_hw