cmake_minimum_required(VERSION 3.8)
project(my_robot_interfaces)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED) # Generates python/C++ code

# Declare your message files
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/Heartbeat.msg"
  "msg/Task.msg"
  "msg/Taskstatus.msg"
  "msg/TaskProgress.msg"
  "action/TaskAssign.action"
)

ament_package()
