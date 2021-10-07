cmake_minimum_required(VERSION 3.0.2)
project(franka_cartesian_controller)

add_compile_options(-std=c++17)

find_package(catkin REQUIRED
  roscpp
  franka_hw
  hardware_interface
  dynamic_reconfigure
  controller_interface
  controller_manager
  message_generation
  geometry_msgs
  std_msgs
  netft_control
)

find_package(Eigen3 REQUIRED)
find_package(Franka 0.7.0 REQUIRED)
find_package(BehaviorTreeV3)

catkin_python_setup()

# messages
add_message_files(
  FILES
  MotionPrimitive.msg
  MotionPrimitiveParam.msg
  MotionPrimitiveInfo.msg
  OSCControllerState.msg
  EndEffectorState.msg
  EndEffectorStateStamped.msg
)

# service
add_service_files(
  FILES
  MotionGeneratorCommand.srv
)

generate_messages(
  DEPENDENCIES
  geometry_msgs
  std_msgs
)

generate_dynamic_reconfigure_options(
  cfg/TuningImpedance.cfg
  cfg/TuningGain.cfg
)

catkin_package(
 INCLUDE_DIRS include
#  LIBRARIES franka_cartesian_controller
 CATKIN_DEPENDS roscpp hardware_interface controller_interface franka_hw netft_control dynamic_reconfigure
#  DEPENDS system_lib
)


add_library(franka_cartesian_controller
  src/operational_space_controller.cpp
  # src/osc_ros_controller.cpp
  src/motion_primitives.cpp
  src/ros_motion_generator.cpp
  src/trajectory_generator.cpp
  src/tuning_impedance.cpp
  src/gain_tuner.cpp
  include/franka_cartesian_controller/franka_hw_ft.h
  include/franka_cartesian_controller/utils.h
)

# add_dependencies(franka_cartesian_controller
#   franka_common_msgs_generate_messages_cpp  # build franka_common_msgs first
# )

target_link_libraries(franka_cartesian_controller
    ${Franka_LIBRARIES}
    ${catkin_LIBRARIES}
    BT::behaviortree_cpp_v3
)

add_dependencies(franka_cartesian_controller
  ${${PROJECT_NAME}_EXPORTED_TARGETS}
  ${catkin_EXPORTED_TARGETS}
  # ${PROJECT_NAME}_gencfg
  # ${PROJECT_NAME}_generate_messages_cpp
)

target_include_directories(franka_cartesian_controller PUBLIC
    ${catkin_INCLUDE_DIRS}
    include
)

# test
catkin_add_gtest(test_utils test/test_utils.cpp)
target_link_libraries(test_utils
    # ${Franka_LIBRARIES}
    ${catkin_LIBRARIES}
)
add_dependencies(franka_cartesian_controller
  ${${PROJECT_NAME}_EXPORTED_TARGETS}
  ${catkin_EXPORTED_TARGETS}
  # ${PROJECT_NAME}_generate_messages_cpp
)

target_include_directories(test_utils PUBLIC
    ${catkin_INCLUDE_DIRS}
    include
)

install(FILES controller_plugin.xml
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)

## franka_control_node
add_executable(franka_control_node_ft
  src/franka_control_node.cpp
)

add_dependencies(franka_control_node_ft
  ${${PROJECT_NAME}_EXPORTED_TARGETS}
  ${catkin_EXPORTED_TARGETS}
)

target_link_libraries(franka_control_node_ft
  ${Franka_LIBRARIES}
  ${catkin_LIBRARIES}
)

target_include_directories(franka_control_node_ft SYSTEM PUBLIC
  ${Franka_INCLUDE_DIRS}
  ${catkin_INCLUDE_DIRS}
  include
)

# install(TARGETS franka_cartesian_controller
#    ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
#    LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
#    RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
#  )

# install(DIRECTORY include/${PROJECT_NAME}/
#   DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION}
#   FILES_MATCHING PATTERN "*.h"
#   PATTERN ".svn" EXCLUDE
# )

# install(DIRECTORY launch
#   DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
# )
