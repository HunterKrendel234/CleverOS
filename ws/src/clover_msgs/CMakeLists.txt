cmake_minimum_required(VERSION 3.8)
project(clover_msgs)

if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/LedState.msg"
  "msg/Marker.msg"
  "msg/MarkerArray.msg"
  "msg/NavTarget.msg"
  "msg/Point2D.msg"
  "msg/State.msg"
  "srv/Execute.srv"
  "srv/GetTelemetry.srv"
  "srv/Navigate.srv"
  "srv/NavigateGlobal.srv"
  "srv/SetAltitude.srv"
  "srv/SetAttitude.srv"
  "srv/SetLEDEffect.srv"
  "srv/SetMarkers.srv"
  "srv/SetPosition.srv"
  "srv/SetRates.srv"
  "srv/SetVelocity.srv"
  "srv/SetYaw.srv"
  "srv/SetYawRate.srv"
  DEPENDENCIES geometry_msgs std_msgs
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
