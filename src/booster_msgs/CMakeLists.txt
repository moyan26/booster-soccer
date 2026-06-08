cmake_minimum_required(VERSION 3.8)
project(booster_msgs)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# Find dependencies
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)

# Generate message interfaces
rosidl_generate_interfaces(${PROJECT_NAME}
  # Message definitions
  "msg/BallDetection.msg"
  "msg/BallDetectionArray.msg"
  "msg/GoalDetection.msg"
  "msg/FieldLineDetection.msg"
  "msg/RobotDetection.msg"
  "msg/FieldDetection.msg"
  "msg/RobotState.msg"
  "msg/GameState.msg"
  "msg/TeamCommand.msg"
  # Service definitions
  "srv/SetRole.srv"
  "srv/GetStatus.srv"
  DEPENDENCIES
    std_msgs
    geometry_msgs
    sensor_msgs
    builtin_interfaces
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
