cmake_minimum_required(VERSION 3.10)
project(robot4ws_kinematics)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()


#Find dependencies
find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(rclpy REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(robot4ws_msgs REQUIRED)
find_package(actuator_msgs REQUIRED)


# Install Python modules
ament_python_install_package(${PROJECT_NAME})

# Install Python executables
install(PROGRAMS
  robot4ws_kinematics/rover_kinematic_node.py
  DESTINATION lib/${PROJECT_NAME})


# Install launch files directory
install(DIRECTORY
  launch
  config
  DESTINATION share/${PROJECT_NAME})

ament_package()