cmake_minimum_required(VERSION 3.8)
project(c2x_msgs)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  # Riferimento di volo dal pianificatore al ponte dei comandi (position_command_bridge).
  "msg/PositionCommand.msg"
  # Stato di un drone per gli altri (separazione fra droni nel ponte dei comandi).
  "msg/DroneState.msg"
  # Prontezza al via, letta da scripts/wait_ready.py.
  "msg/ExplorationReady.msg"
  # Traiettoria polinomiale fra il pianificatore EPIC e il suo server di traiettoria (esploratore).
  "msg/PolyTraj.msg"
  DEPENDENCIES std_msgs geometry_msgs builtin_interfaces
)

ament_export_dependencies(rosidl_default_runtime)

ament_package()
