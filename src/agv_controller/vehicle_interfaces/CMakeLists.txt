cmake_minimum_required(VERSION 3.8)
project(vehicle_interfaces)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/Position6D.msg"
  "msg/RobotStatus.msg"
  "srv/RobotControl.srv"
  "srv/SetJob.srv"
  "srv/ManualCommand.srv"
  "srv/MeasureLap.srv"
  "srv/SetMvLift.srv"
  "srv/ResetOdometry.srv"
  "srv/SetParms.srv"
  DEPENDENCIES std_msgs
)

ament_package()
