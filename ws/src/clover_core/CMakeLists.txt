cmake_minimum_required(VERSION 3.8)
project(clover_core)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgproc)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)

add_library(camera_splitter_node SHARED
  src/camera_splitter_node.cpp
)
target_compile_features(camera_splitter_node PUBLIC cxx_std_20)
target_include_directories(camera_splitter_node PRIVATE ${OpenCV_INCLUDE_DIRS})
ament_target_dependencies(camera_splitter_node
  cv_bridge
  rclcpp
  rclcpp_components
  sensor_msgs
  std_msgs
)
target_link_libraries(camera_splitter_node ${OpenCV_LIBRARIES})
rclcpp_components_register_nodes(camera_splitter_node "clover_core::CameraSplitterNode")

install(TARGETS camera_splitter_node
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

ament_export_dependencies(cv_bridge rclcpp rclcpp_components sensor_msgs std_msgs)
ament_package()
