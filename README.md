# Controllers for franka robot

## Requirements

- `ros-kinetic` for Ubuntu 16.04, `ros-melodic` for Ubuntu 18.04
- realtime kernel and `libfranka` version 0.7.1: the installation guide can be found [here](https://frankaemika.github.io/docs/installation_linux.html). Need to checkout to tag `0.7.1` and build from source
- `python`

## installation

- create a catkin workspace if you dont have one

      mkdir -p catkin_ws/src && cd catkin_ws
      catkin_init_workspace
      catkin_make
  this will throw an error. This is fine and you can proceed to the next step

- clone this repo to the `src` folder of your `$CATKIN_WS`
- install dependencies

      pip install wstool
      cd $CATKIN_WS/src
      wstool init .
      wstool merge franka_controllers/dependencies.rosinstall
      wstool update
  if you have installed `franka_ros`, choose *skip* if asked

      rosdep update
      rosdep install --from-paths . --ignore-src -r -y --skip-keys libfranka

- build packages

      cd $CATKIN_WS
      catkin_make -DCMAKE_BUILD_TYPE=Release -DFranka_DIR:PATH=/path/to/libfranka/build

- finally run

      source $CATKIN_WS/devel/setup.sh
  you can also add this line to `.bashrc` to avoid repeat it every time.

### additional setup for tuning controller

- install `BehaviorTree.CPP`

      sudo apt-get install libzmq3-dev libboost-dev
      git clone git@github.com:BehaviorTree/BehaviorTree.CPP.git
      cd BehaviorTree.CPP
      mkdir build && cd build
      cmake ..
      make
      sudo make install

- make the `cfg` file executable by navigating to `cfg` folder in `franka_cartesian_controller` and run `chmod a+x tuningController.cfg`
- make the python scripts executable by ros

      roscd franka_cartesian_controller
      cd scipts
      chmod a+x clear_error.py set_load.py controller_state_monitor.py


<!-- - recompile `geometry2` package for python3 (assume that you use `conda`)

      conda install catkin-pkg rospkg
      cd $CATKIN_WS
      wstool init
      wstool set -y src/geometry2 --git https://github.com/ros/geometry2 -v 0.6.5
      wstool up
      rosdep install --from-paths src --ignore-src -y -r -->

<!-- ### Installation

- install [`catkin_tool`](https://catkin-tools.readthedocs.io/en/latest/)
- build the ROS package -->

## Usage

- The simplest way to use this package is through the `MotionGenerator` class in `franka_cartesian_controller` package. Refer to the file `motion_generator.py` for the documentation and `move_to_pose_example.py` in the `script` folder of `franka_cartesian_controller` for an example
- To run the above examples (or to use the package in general), start the controller by running

      roslaunch franka_cartesian_controller motion_generator_ft.launch

### tune cartesian controller

repeat for each control law:

- open file `tuning_config.yaml` and change `tuning_impedance/control_law` and corresponding default `tuning_impedance/gain/P`
- run `roslaunch franka_cartesian_controller tuning_impedance.launch` (call this the *main terminal*)
- in another terminal, run `rosrun rqt_reconfigure rqt_reconfigure` to open the GUI
- choose axis to tune (x, y, z). Choose `none` will return to default pos
- after choosing an axis, wait until the main terminal printing *Current stiffness estimation*
- adjust the gain based on the chosen axis to achieve the desired stiffness
- record the gain

testing position control error on position tracking for each control law:

- open file `tuning_config.yaml` and change `gain_tuner/control_law` and corresponding gain `gain_tuner/gain/P`
- run `roslaunch franka_cartesian_controller gain_tuner.launch`
- record the read position error on the terminal

<!-- ### Files description

- `operational_space_controller.h`: implementation of the hybrid motion force controller
- `osc_ros_controller.h`: ROS interface for the operational space controller
- `trajectory_gererator.h`: point-to-point trajectory generator in joint and task space
- `motion_primitives.h`: implementaion of motion primitives
- `ros_motion_generator.h`: ROS interface to generate motion for robot using the controllers and motion primitives -->

<!-- ## franka_joint_position_controllers -->

## Known errors

- get an error `make[1]: *** No rule to make target 'debian/canonical-certs.pem', needed by 'certs/x509_certificate_list'.  Stop.` when runnning `fakeroot ...`: run `scripts/config --disable SYSTEM_TRUSTED_KEYS` ([source](https://askubuntu.com/questions/1329538/compiling-the-kernel-5-11-11))
