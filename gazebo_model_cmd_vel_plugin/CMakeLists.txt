cmake_minimum_required(VERSION 3.8)
project(gazebo_model_cmd_vel_plugin)

find_package(ament_cmake REQUIRED)
find_package(ignition-gazebo6 REQUIRED)

add_library(${PROJECT_NAME} SHARED src/ModelCmdVelPlugin.cc)
target_link_libraries(${PROJECT_NAME}
  ignition-gazebo6::ignition-gazebo6
)

target_include_directories(${PROJECT_NAME}
  PRIVATE
    ${ignition-gazebo6_INCLUDE_DIRS}
)

install(TARGETS ${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

ament_package()
