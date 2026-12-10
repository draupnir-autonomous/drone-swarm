cmake_minimum_required(VERSION 3.8)
project(esploratore)

# Pianificatore di esplorazione: EPIC (Geng, Ning, Zhang, Zhou, RA-L 2025) portato da ROS1 Noetic a
# ROS2 Jazzy. Origine e modifiche in PROVENIENZA.md. Licenza GPL-3.0 (come EPIC).

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_FLAGS_RELEASE "-O3")
set(CMAKE_CXX_FLAGS_RELWITHDEBINFO "-O3 -g")
set(CMAKE_C_FLAGS_RELEASE "-O3")
set(CMAKE_C_FLAGS_RELWITHDEBINFO "-O3 -g")

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(c2x_msgs REQUIRED)
find_package(message_filters REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(PCL REQUIRED COMPONENTS common filters kdtree search segmentation)
find_package(OpenCV REQUIRED)
find_package(OpenMP REQUIRED)

include_directories(include ${EIGEN3_INCLUDE_DIR} ${PCL_INCLUDE_DIRS} ${OpenCV_INCLUDE_DIRS})
add_definitions(${PCL_DEFINITIONS})

# Risolutore LKH (C, nessuna dipendenza da ROS): si chiama via file .par/.tsp (solveTSPLKH).
file(GLOB LKH_SRC src/lkh/*.c)
add_library(esploratore_lkh STATIC ${LKH_SRC} src/lkh/lkh_interface.cpp)
target_include_directories(esploratore_lkh PRIVATE include/lkh_tsp_solver)
# -fcommon: LKH.h definisce le globali in ogni file C (lecito fino a GCC 9, -fno-common da GCC 10).
target_compile_options(esploratore_lkh PRIVATE -w $<$<COMPILE_LANGUAGE:C>:-fcommon>)
set_target_properties(esploratore_lkh PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_link_libraries(esploratore_lkh m)

# Nucleo di EPIC: mappa su nuvola (ikd-Tree), grafo topologico, frontiere e punti di vista,
# ricerca a bolle, traiettorie MINCO, gestore dell'esplorazione e macchina a stati.
add_library(esploratore_nucleo STATIC
  src/lidar_map/ikd_Tree.cpp
  src/lidar_map/lidar_map_interface.cpp
  src/lidar_map/sim_lio.cpp
  src/pointcloud_topo/bubble_split.cpp
  src/pointcloud_topo/historical_odom_graph.cpp
  src/pointcloud_topo/parallel_bubble_astar.cpp
  src/pointcloud_topo/topo_skeleton_graph.cpp
  src/frontier_manager/frontier_manager.cpp
  src/frontier_manager/frontier_viszer.cpp
  src/frontier_manager/global_planning.cpp
  src/frontier_manager/strato_foto.cpp
  src/frontier_manager/raycast.cpp
  src/path_searching/bubble_astar.cpp
  src/plan_manage/planner_manager.cpp
  src/traj_utils/planning_visualization.cpp
  src/poly_traj/polynomial_traj.cpp
  src/epic_planner/fast_exploration_fsm.cpp
  src/epic_planner/fast_exploration_manager.cpp
  src/epic_planner/fsm_utils.cpp
  src/epic_planner/missione.cpp
  src/epic_planner/politica.cpp
)
ament_target_dependencies(esploratore_nucleo rclcpp std_msgs std_srvs sensor_msgs nav_msgs
  geometry_msgs visualization_msgs builtin_interfaces c2x_msgs message_filters pcl_conversions)
target_link_libraries(esploratore_nucleo esploratore_lkh ${PCL_LIBRARIES} ${OpenCV_LIBS}
  OpenMP::OpenMP_CXX)

add_executable(esploratore_node src/epic_planner/exploration_node.cpp)
target_link_libraries(esploratore_node esploratore_nucleo)

add_executable(esploratore_traj_server src/plan_manage/traj_server.cpp)
target_link_libraries(esploratore_traj_server esploratore_nucleo)

install(TARGETS esploratore_node esploratore_traj_server DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config/ DESTINATION share/${PROJECT_NAME}/config)
install(DIRECTORY modelli/ DESTINATION share/${PROJECT_NAME}/modelli)

ament_package()
