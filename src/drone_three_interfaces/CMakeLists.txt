cmake_minimum_required(VERSION 3.8)
project(drone_three_interfaces)
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/CameraHealth.msg"
  "msg/SyncedPair.msg"
  "msg/VioStatus.msg"
  "msg/MapStatus.msg"
  "msg/Obstacle.msg"
  "msg/ObstacleArray.msg"
  "msg/DynamicObject.msg"
  "msg/DynamicObjectArray.msg"
  "msg/CollisionRisk.msg"
  "msg/GlassDetection.msg"
  "msg/GlassDetectionArray.msg"
  "msg/VoxelGrid.msg"
  "msg/PlanStatus.msg"
  "msg/LocalTrajectory.msg"
  "msg/FlightCommand.msg"
  "msg/MissionState.msg"
  "msg/Px4BridgeStatus.msg"
  DEPENDENCIES std_msgs builtin_interfaces geometry_msgs)
ament_export_dependencies(rosidl_default_runtime)
ament_package()
