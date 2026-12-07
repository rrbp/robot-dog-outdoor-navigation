cmake_minimum_required(VERSION 3.8)
project(dog_nav_interfaces)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/LocalizationStatus.msg"
  "msg/MapUpdateNotice.msg"
  "msg/NavEvent.msg"
  "msg/NavStatus.msg"
  "msg/PlaceCandidate.msg"
  "msg/Place.msg"
  "msg/RoadSegment.msg"
  "msg/BaseState.msg"
  "srv/FindPlace.srv"
  "srv/ListPlaces.srv"
  "srv/GetPlaceInfo.srv"
  "srv/FindRoad.srv"
  "srv/GetRobotState.srv"
  "srv/PreviewRoute.srv"
  "srv/StartNavigation.srv"
  "srv/AgentMotion.srv"
  "srv/GetNavStatus.srv"
  "srv/CancelNavigation.srv"
  "srv/CloseRoad.srv"
  "srv/ReopenRoad.srv"
  DEPENDENCIES builtin_interfaces geometry_msgs
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
