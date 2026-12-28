cmake_minimum_required(VERSION 3.8)
project(delivery_drone_cpp)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(mavros_msgs REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(rclcpp REQUIRED)

foreach(node arming_node altitude_hold_node gripper_control_node)
  add_executable(${node} src/${node}.cpp)
  ament_target_dependencies(${node} geometry_msgs mavros_msgs rcl_interfaces rclcpp)
  install(TARGETS ${node} DESTINATION lib/${PROJECT_NAME})
endforeach()

install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})

ament_package()
