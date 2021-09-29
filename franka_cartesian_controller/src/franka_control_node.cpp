// Copyright (c) 2017 Franka Emika GmbH
// Use of this source code is governed by the Apache-2.0 license, see LICENSE
//
// add force_torque_sensor hardware interface
#include <actionlib/server/simple_action_server.h>
#include <controller_manager/controller_manager.h>
#include <franka/exception.h>
#include <franka/robot.h>

#include <algorithm>
#include <atomic>
// #include <franka_hw/franka_hw.h>
#include <franka_cartesian_controller/franka_hw_ft.h>
#include <franka_hw/services.h>
#include <franka_msgs/ErrorRecoveryAction.h>
#include <netft_control/netft_rdt_driver.h>
#include <ros/ros.h>

using franka_hw::ServiceContainer;

int main(int argc, char** argv)
{
  ros::init(argc, argv, "franka_control_node");

  ros::NodeHandle public_node_handle;
  ros::NodeHandle node_handle("~");

  // change here
  franka_hw::FrankaHWForceTorqueSensor franka_control;
  if (!franka_control.init(public_node_handle, node_handle))
  {
    ROS_ERROR(
        "franka_control_node: Failed to initialize FrankaHW class. Shutting "
        "down!");
    return 1;
  }

  franka::Robot& robot = franka_control.robot();
  std::shared_ptr<netft_rdt_driver::NetFTRDTDriver> netft =
      franka_control.netft();

  std::atomic_bool has_error(false);

  ServiceContainer services;
  franka_hw::setupServices(robot, node_handle, services);

  actionlib::SimpleActionServer<franka_msgs::ErrorRecoveryAction>
      recovery_action_server(
          node_handle, "error_recovery",
          [&](const franka_msgs::ErrorRecoveryGoalConstPtr&)
          {
            try
            {
              robot.automaticErrorRecovery();
              has_error = false;
              recovery_action_server.setSucceeded();
              ROS_INFO("Recovered from error");
            }
            catch (const franka::Exception& ex)
            {
              recovery_action_server.setAborted(
                  franka_msgs::ErrorRecoveryResult(), ex.what());
            }
          },
          false);

  // Initialize robot state before loading any controller
  geometry_msgs::WrenchStamped data;
  if (franka_control.isConnectFT())
  {
    if (netft->waitForNewData())
    {
      netft->getData(data);
    }
  }
  franka_control.update(robot.readOnce(), data);

  controller_manager::ControllerManager control_manager(&franka_control,
                                                        public_node_handle);

  recovery_action_server.start();

  // Start background threads for message handling
  ros::AsyncSpinner spinner(4);
  spinner.start();

  while (ros::ok())
  {
    ros::Time last_time = ros::Time::now();

    // Wait until controller has been activated or error has been recovered
    while (!franka_control.controllerActive() || has_error)
    {
      // change here: update force torque sensor signal
      if (franka_control.isConnectFT())
      {
        geometry_msgs::WrenchStamped data;
        netft->getData(data);
      }
      franka_control.update(robot.readOnce(), data);

      ros::Time now = ros::Time::now();
      control_manager.update(now, now - last_time);
      franka_control.checkJointLimits();
      last_time = now;

      if (!ros::ok())
      {
        return 0;
      }
    }

    try
    {
      // Run control loop. Will exit if the controller is switched.
      franka_control.control(
          [&](const ros::Time& now, const ros::Duration& period)
          {
            if (period.toSec() == 0.0)
            {
              // update force torque
              if (franka_control.isConnectFT())
              {
                geometry_msgs::WrenchStamped data;
                netft->getData(data);
                franka_control.updateFTSensor(data);
              }
              // Reset controllers before starting a motion
              control_manager.update(now, period, true);
              franka_control.checkJointLimits();
              franka_control.reset();
            }
            else
            {
              if (franka_control.isConnectFT())
              {
                geometry_msgs::WrenchStamped data;
                netft->getData(data);
                franka_control.updateFTSensor(data);
              }
              control_manager.update(now, period);
              franka_control.checkJointLimits();
              franka_control.enforceLimits(period);
            }
            return ros::ok();
          });
    }
    catch (const franka::ControlException& e)
    {
      ROS_ERROR("%s", e.what());
      has_error = true;
    }
  }

  return 0;
}
