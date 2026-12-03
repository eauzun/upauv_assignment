cmake_minimum_required(VERSION 3.8)
project(up_week3)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(vision_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(OpenCV REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(Eigen3 REQUIRED)

include_directories(includes)

add_executable(range_sim
  code/RangeSim/main.cpp
  code/RangeSim/RangeSim.cpp)
ament_target_dependencies(range_sim rclcpp sensor_msgs)

add_executable(dvl_sim
  code/DvlSim/main.cpp
  code/DvlSim/DvlSim.cpp)
ament_target_dependencies(dvl_sim rclcpp nav_msgs geometry_msgs)

add_executable(raw_odometry
  code/RawOdometry/main.cpp
  code/RawOdometry/RawOdometry.cpp)
ament_target_dependencies(raw_odometry rclcpp sensor_msgs geometry_msgs nav_msgs)

add_executable(state_estimator
  code/StateEstimator/main.cpp
  code/StateEstimator/StateEstimator.cpp)
ament_target_dependencies(state_estimator rclcpp sensor_msgs nav_msgs geometry_msgs tf2_ros)
target_link_libraries(state_estimator Eigen3::Eigen)

add_library(navigation_core STATIC code/Navigation/Navigation.cpp)
target_include_directories(navigation_core PUBLIC includes)
add_executable(maze_explorer code/MazeExplorer/main.cpp code/MazeExplorer/MazeExplorer.cpp)
ament_target_dependencies(maze_explorer rclcpp rcl_interfaces geometry_msgs nav_msgs sensor_msgs std_msgs vision_msgs)
target_link_libraries(maze_explorer navigation_core)

install(TARGETS range_sim dvl_sim raw_odometry state_estimator maze_explorer
  DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS eval/evaluate_run.py eval/sensor_dropout.py eval/plot_results.py eval/recheck_hold.py
  DESTINATION lib/${PROJECT_NAME})
install(FILES eval/metrics.py DESTINATION lib/${PROJECT_NAME})
install(FILES README.md DESTINATION share/${PROJECT_NAME})
install(DIRECTORY docs DESTINATION share/${PROJECT_NAME})
install(DIRECTORY worlds models config launch DESTINATION share/${PROJECT_NAME})

ament_package()
