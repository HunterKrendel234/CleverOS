cmake_minimum_required(VERSION 3.8)
project(clover_bringup)

find_package(ament_cmake REQUIRED)

install(DIRECTORY config launch maps examples camera_info
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
