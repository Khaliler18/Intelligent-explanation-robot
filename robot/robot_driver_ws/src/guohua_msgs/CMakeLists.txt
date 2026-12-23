cmake_minimum_required(VERSION 3.8)
project(guohua_msgs)
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/ArmTargetPoses.msg" "msg/ArmStatus.msg" "msg/HandCommand.msg"
  "msg/HandSideState.msg" "msg/HandState.msg" "msg/CameraStatus.msg"
  "srv/ArmReady.srv" "srv/ArmStop.srv" "srv/ChangeArmCtrlMode.srv"
  "srv/HandPrepare.srv" "srv/HandClearError.srv" "srv/HandStop.srv" "srv/HandConfigure.srv"
  "srv/ComputeArmFK.srv" "srv/ComputeArmIK.srv"
  "srv/BaseMoveRaw.srv" "srv/BaseStop.srv" "srv/BaseDrive.srv"
  "srv/BaseQueryOdometry.srv" "srv/BaseQueryStatus.srv"
  DEPENDENCIES std_msgs geometry_msgs)
ament_export_dependencies(rosidl_default_runtime)
ament_package()
