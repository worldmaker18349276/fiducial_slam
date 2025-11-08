cmake_minimum_required(VERSION 3.8)
project(fiducial_slam)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(fiducial_msgs REQUIRED)
find_package(OpenCV REQUIRED)

include_directories(include)
add_executable(fiducial_slam
  src/fiducial_slam.cpp
  src/transform_with_covariance.cpp
)
ament_target_dependencies(fiducial_slam
  rclcpp
  geometry_msgs
  tf2
  tf2_geometry_msgs
  visualization_msgs
  fiducial_msgs
  OpenCV
)

install(TARGETS fiducial_slam
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
