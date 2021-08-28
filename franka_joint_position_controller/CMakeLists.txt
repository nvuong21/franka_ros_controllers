cmake_minimum_required(VERSION 3.0.2)
project(franka_joint_position_controller)

add_compile_options(-std=c++17)

find_package(catkin REQUIRED
  roscpp
  franka_hw
  hardware_interface
  controller_interface
  controller_manager
  message_generation
  geometry_msgs
  std_msgs
)

find_package(Eigen3 REQUIRED)
find_package(Franka 0.7.0 REQUIRED)

# catkin_python_setup()

# messages
add_message_files(
  FILES
  FrankaSimpleState.msg
)

# service
# add_service_files(
#   FILES
# )

generate_messages(
  # DEPENDENCIES
  # geometry_msgs
  # std_msgs
)

catkin_package(
 INCLUDE_DIRS include
#  LIBRARIES franka_joint_position_controller
 CATKIN_DEPENDS roscpp hardware_interface controller_interface franka_hw
#  DEPENDS system_lib
)

add_library(franka_joint_position_controller
  src/joint_position_controller.cpp
  src/trajectory_generator.cpp
  src/calibration_controller.cpp
)

# add_dependencies(franka_joint_position_controller
#   franka_common_msgs_generate_messages_cpp  # build franka_common_msgs first
# )

target_link_libraries(franka_joint_position_controller
    ${Franka_LIBRARIES}
    ${catkin_LIBRARIES}
)

add_dependencies(franka_joint_position_controller
  ${${PROJECT_NAME}_EXPORTED_TARGETS}
  ${catkin_EXPORTED_TARGETS}
  # ${PROJECT_NAME}_generate_messages_cpp
)

target_include_directories(franka_joint_position_controller PUBLIC
    ${catkin_INCLUDE_DIRS}
    include
)

# test
# catkin_add_gtest(test_utils test/test_utils.cpp)
# target_link_libraries(test_utils
#     # ${Franka_LIBRARIES}
#     ${catkin_LIBRARIES}
# )
# add_dependencies(franka_joint_position_controller
#   ${${PROJECT_NAME}_EXPORTED_TARGETS}
#   ${catkin_EXPORTED_TARGETS}
#   # ${PROJECT_NAME}_generate_messages_cpp
# )

# target_include_directories(test_utils PUBLIC
#     ${catkin_INCLUDE_DIRS}
#     include
# )

# install(FILES controller_plugin.xml
#   DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
# )

## franka_control_node
# add_executable(franka_control_node
#   src/franka_control_node.cpp
# )

# add_dependencies(franka_control_node
#   ${${PROJECT_NAME}_EXPORTED_TARGETS}
#   ${catkin_EXPORTED_TARGETS}
# )

# target_link_libraries(franka_control_node
#   ${Franka_LIBRARIES}
#   ${catkin_LIBRARIES}
# )

# target_include_directories(franka_control_node SYSTEM PUBLIC
#   ${Franka_INCLUDE_DIRS}
#   ${catkin_INCLUDE_DIRS}
#   include
# )
