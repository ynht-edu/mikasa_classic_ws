cmake_minimum_required(VERSION 3.16)
project(mikasa_mavros)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(mavros_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(mikasa_interfaces REQUIRED)

add_executable(bridge_node src/bridge.cpp src/bridge_main.cpp)
target_include_directories(bridge_node PRIVATE include)
ament_target_dependencies(bridge_node
  rclcpp geometry_msgs mavros_msgs std_msgs std_srvs tf2 tf2_ros tf2_geometry_msgs mikasa_interfaces)

install(TARGETS bridge_node RUNTIME DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})

ament_package()
