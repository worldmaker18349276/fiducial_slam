cmake_minimum_required(VERSION 3.8)
project(fiducial_detect)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(OpenCV REQUIRED)
find_package(fiducial_msgs REQUIRED)

add_executable(fiducial_detect src/fiducial_detect.cpp)
ament_target_dependencies(fiducial_detect
  rclcpp
  sensor_msgs
  cv_bridge
  OpenCV
  fiducial_msgs
)

install(TARGETS fiducial_detect
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()

