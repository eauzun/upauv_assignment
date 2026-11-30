cmake_minimum_required(VERSION 3.8)
project(up_week3)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(tf2_ros REQUIRED)

include_directories(includes)

# C++ dugumleri (dvl_sim, range_sim, state_estimator, maze_explorer) sonraki adimlarda eklenecek

install(DIRECTORY worlds models config launch DESTINATION share/${PROJECT_NAME})

ament_package()
