# Controllers for franka robot

## Requirements

- `ros-kinetic` for Ubuntu 16.04, `ros-melodic` for Ubuntu 18.04 http://wiki.ros.org/ROS/Installation
- `python`

## installation

### Building libfranka


To build ``libfranka``, install the following dependencies from Ubuntu's package manager::

    sudo apt install build-essential cmake git libpoco-dev libeigen3-dev

Then, download the source code by cloning ``libfranka`` from `GitHub <https://github.com/frankaemika/libfranka>`__:

.. code-block:: shell

    git clone --recursive https://github.com/frankaemika/libfranka
    cd libfranka
    git checkout 0.7.1
    git submodule update

In the source directory, create a build directory and run CMake:

.. code-block:: shell

    mkdir build
    cd build
    cmake -DCMAKE_BUILD_TYPE=Release ..
    cmake --build .

Note the installation path `LIBFRANKA_BUILD_PATH` (the path lead to your `build` folder) which will be needed to build the `franka_controllers` package

### install `franka_controllers` (this repo)

- create a catkin workspace if you dont have one

      mkdir -p catkin_ws/src && cd catkin_ws
      <!-- catkin_init_workspace -->
      catkin_make
  this might throw an error. This is fine and you can proceed to the next step

- clone this repo to the `src` folder of your `$CATKIN_WS`

      git clone https://github.com/nvuong21/franka_controllers.git

- install dependencies

      pip install wstool
      cd $CATKIN_WS/src
      wstool init .
      wstool merge franka_controllers/dependencies.rosinstall
      wstool update
  if you have installed `franka_ros`, choose *skip* if asked

      rosdep update
      rosdep install --from-paths . --ignore-src -r -y --skip-keys libfranka

- build packages (change `LIBFRANKA_BUILD_PATH` to your real path)

      cd $CATKIN_WS
      catkin_make -DCMAKE_BUILD_TYPE=Release -DFranka_DIR:PATH=LIBFRANKA_BUILD_PATH

- finally run

      source $CATKIN_WS/devel/setup.sh
  you can also add this line to `.bashrc` to avoid repeat it every time.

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

### install the realtime kernel

please follow this guide https://frankaemika.github.io/docs/installation_linux.html#setting-up-the-real-time-kernel

## Usage

- The simplest way to use this package is through the `MotionGenerator` class in `franka_cartesian_controller` package. Refer to the file `motion_generator.py` for the documentation and `move_to_pose_example.py` in the `script` folder of `franka_cartesian_controller` for an example
- To run the above examples (or to use the package in general), start the controller by running

      roslaunch franka_cartesian_controller motion_generator_ft.launch

<!-- ### Files description

- `operational_space_controller.h`: implementation of the hybrid motion force controller
- `osc_ros_controller.h`: ROS interface for the operational space controller
- `trajectory_gererator.h`: point-to-point trajectory generator in joint and task space
- `motion_primitives.h`: implementaion of motion primitives
- `ros_motion_generator.h`: ROS interface to generate motion for robot using the controllers and motion primitives -->

<!-- ## franka_joint_position_controllers -->

## Known errors

- get an error `make[1]: *** No rule to make target 'debian/canonical-certs.pem', needed by 'certs/x509_certificate_list'.  Stop.` when runnning `fakeroot ...`: run `scripts/config --disable SYSTEM_TRUSTED_KEYS` ([source](https://askubuntu.com/questions/1329538/compiling-the-kernel-5-11-11))
- issues related to `yaml`: try downgrading by running `pip install yaml==5.4.1`