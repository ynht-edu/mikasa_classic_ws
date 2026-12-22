cmake_minimum_required(VERSION 3.16)
project(mikasa_viz)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(Eigen3 REQUIRED)

add_executable(scene_markers_node src/scene_markers.cpp src/scene_markers_main.cpp)
target_include_directories(scene_markers_node PRIVATE include)
target_link_libraries(scene_markers_node Eigen3::Eigen)
ament_target_dependencies(scene_markers_node rclcpp geometry_msgs nav_msgs std_msgs visualization_msgs)

add_executable(drone_markers_node src/drone_markers.cpp src/drone_markers_main.cpp)
target_include_directories(drone_markers_node PRIVATE include)
ament_target_dependencies(drone_markers_node rclcpp nav_msgs visualization_msgs)

add_executable(setpoint_markers_node src/setpoint_markers.cpp src/setpoint_markers_main.cpp)
target_include_directories(setpoint_markers_node PRIVATE include)
ament_target_dependencies(setpoint_markers_node
  rclcpp geometry_msgs nav_msgs visualization_msgs tf2 tf2_ros tf2_geometry_msgs)

install(TARGETS scene_markers_node drone_markers_node setpoint_markers_node RUNTIME DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})

ament_package()
