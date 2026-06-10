cmake_minimum_required(VERSION 3.0.2)
project(darko_risk_mapper)

add_compile_options(-std=c++17)
set(CMAKE_CXX_STANDARD 17)

find_package(catkin REQUIRED COMPONENTS
  nav_msgs
  roscpp
  rospy
  sensor_msgs
  std_msgs
  pcl_ros
  pcl_conversions
  laser_geometry
  obstacle_detector
)

catkin_package(
  INCLUDE_DIRS include
  CATKIN_DEPENDS nav_msgs roscpp rospy sensor_msgs std_msgs pcl_ros pcl_conversions laser_geometry obstacle_detector
)

include_directories(
  include
  ${catkin_INCLUDE_DIRS}
)

add_executable(risk_local_map src/risk_local_map.cpp src/risk_calculator.cpp src/risk_local_map_main.cpp)
add_dependencies(risk_local_map ${catkin_EXPORTED_TARGETS})
target_link_libraries(risk_local_map ${catkin_LIBRARIES})

add_executable(cmd_vel_noiser src/cmd_vel_noiser.cpp)
add_dependencies(cmd_vel_noiser ${catkin_EXPORTED_TARGETS})
target_link_libraries(cmd_vel_noiser ${catkin_LIBRARIES})

add_executable(merge_mapper src/map_merger.cpp)
add_dependencies(merge_mapper ${catkin_EXPORTED_TARGETS})
target_link_libraries(merge_mapper ${catkin_LIBRARIES})

add_executable(risk_maps_std src/risk_maps_std.cpp)
add_dependencies(risk_maps_std ${catkin_EXPORTED_TARGETS})
target_link_libraries(risk_maps_std ${catkin_LIBRARIES})

catkin_install_python(PROGRAMS
  scripts/risk_area_map.py
  scripts/area_check.py
  scripts/bumper_converter.py
  scripts/teleport_in_goal.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)
