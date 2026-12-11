cmake_minimum_required(VERSION 3.8)
project(navigation)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)

# Path controller
add_executable(path_controller
  src/path_controller.cpp
)

ament_target_dependencies(path_controller
  rclcpp
  geometry_msgs
  nav_msgs
  sensor_msgs
  std_msgs
  tf2
  tf2_ros
)

# Mission FSM
add_executable(mission_fsm
  src/mission_fsm.cpp
)

ament_target_dependencies(mission_fsm
  rclcpp
  geometry_msgs
  std_msgs
  std_srvs
)

add_executable(exploration_node src/exploration_node.cpp)
ament_target_dependencies(exploration_node rclcpp geometry_msgs nav_msgs sensor_msgs std_msgs)

add_executable(velocity_gate src/velocity_gate.cpp)
ament_target_dependencies(velocity_gate rclcpp geometry_msgs std_msgs sensor_msgs)

# Install executables
install(TARGETS
  path_controller
  mission_fsm
  velocity_gate
  exploration_node
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
