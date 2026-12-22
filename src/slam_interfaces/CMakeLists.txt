cmake_minimum_required(VERSION 3.8)
project(slam_interfaces)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)

find_package(std_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(rtabmap_msgs REQUIRED)

find_package(sensor_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/VisualKeyframe.msg"
  "msg/LidarKeyframe.msg"
  DEPENDENCIES std_msgs nav_msgs rtabmap_msgs sensor_msgs
)

ament_export_dependencies(rosidl_default_runtime)

ament_package()