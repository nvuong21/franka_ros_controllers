# Controllers for franka robot

## installation

### (host) realtime kernel

- follow this [link](https://frankaemika.github.io/docs/installation_linux.html#setting-up-the-real-time-kernel) to install the realtime kernel

## franka_cartesian_controller

An implementation for the operational space controller and control mode

### Dependency

- `ros-kinetic` for Ubuntu 16.04, `ros-melodic` for Ubuntu 18.04 
- `libfranka` version 0.7.1: the installation guide can be found [here](https://frankaemika.github.io/docs/installation_linux.html). Note that you need to install from source to install `libfranka` version 0.7.1
- `franka_ros` for the corresponding ROS version

<!-- - recompile `geometry2` package for python3 (assume that you use `conda`)

      conda install catkin-pkg rospkg
      cd $CATKIN_WS
      wstool init
      wstool set -y src/geometry2 --git https://github.com/ros/geometry2 -v 0.6.5
      wstool up
      rosdep install --from-paths src --ignore-src -y -r -->

### Installation

- install [`catkin_tool`](https://catkin-tools.readthedocs.io/en/latest/)
- build the ROS package

### Usage

- run the controller
- send command in terms of motion primitives
- visualize

### Files description

- `operational_space_controller.h`: implementation of the hybrid motion force controller
- `osc_ros_controller.h`: ROS interface for the operational space controller
- `trajectory_gererator.h`: point-to-point trajectory generator in joint and task space
- `motion_primitives.h`: implementaion of motion primitives
- `ros_motion_generator.h`: ROS interface to generate motion for robot using the controllers and motion primitives

## franka_joint_position_controllers

## Known errors

- get an error `make[1]: *** No rule to make target 'debian/canonical-certs.pem', needed by 'certs/x509_certificate_list'.  Stop.` when runnning `fakeroot ...`: run `scripts/config --disable SYSTEM_TRUSTED_KEYS` ([source](https://askubuntu.com/questions/1329538/compiling-the-kernel-5-11-11))

## TODO

- add installation for dependencies
  - `netft`

