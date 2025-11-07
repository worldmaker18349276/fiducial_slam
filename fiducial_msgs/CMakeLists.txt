cmake_minimum_required(VERSION 3.8)
project(fiducial_msgs)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/Fiducial.msg"
  "msg/FiducialArray.msg"
  "msg/FiducialMapEntry.msg"
  "msg/FiducialMapEntryArray.msg"
  "msg/FiducialTransform.msg"
  "msg/FiducialTransformArray.msg"
  "srv/InitializeMap.srv"
  DEPENDENCIES std_msgs geometry_msgs
)

ament_package()
