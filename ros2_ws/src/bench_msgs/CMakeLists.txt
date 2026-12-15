cmake_minimum_required(VERSION 3.5)
project(bench_msgs)

find_package(ament_cmake REQUIRED)
find_package(action_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(
  ${PROJECT_NAME}
  # 单控租约仲裁与动作播放消息/服务/Action（control_arbiter & action_player 提供实现）
  "msg/LeaseState.msg"
  "msg/ActionInfo.msg"
  "msg/PlaybackStatus.msg"
  "srv/AcquireLease.srv"
  "srv/HeartbeatLease.srv"
  "srv/ReleaseLease.srv"
  "srv/ListActions.srv"
  "srv/CancelPlayback.srv"
  "action/PlayAction.action"
  # 台架控制服务：仿真 / Agent / 电机后端 / 重力前馈（bench_manager 提供实现）
  "srv/GetBenchOptions.srv"
  "srv/GetAgentStatus.srv"
  "srv/StartSimulation.srv"
  "srv/StopSimulation.srv"
  "srv/StartAgent.srv"
  "srv/StopAgent.srv"
  "srv/StartMotorBackend.srv"
  "srv/StopMotorBackend.srv"
  "srv/MotorBackendCommand.srv"
  "srv/GetUnitLog.srv"
  "srv/StartGravityFeedforward.srv"
  "srv/StopGravityFeedforward.srv"
  "srv/SetGravityFeedforwardGain.srv"
  DEPENDENCIES action_msgs
)

ament_export_dependencies(rosidl_default_runtime)

ament_package()
