cmake_minimum_required(VERSION 3.16)
project(mikasa_transport)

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
find_package(std_srvs REQUIRED)
find_package(mikasa_interfaces REQUIRED)
find_package(ros_gz_interfaces REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(Eigen3 REQUIRED)

add_library(min_jerk src/min_jerk.cpp)
target_include_directories(min_jerk PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(min_jerk PUBLIC Eigen3::Eigen)

add_executable(transport_node src/transport.cpp src/transport_main.cpp)
target_link_libraries(transport_node min_jerk)
ament_target_dependencies(transport_node
  rclcpp geometry_msgs nav_msgs std_msgs std_srvs mikasa_interfaces tf2 tf2_ros tf2_geometry_msgs)

add_executable(scenario_node src/scenario.cpp src/scenario_main.cpp)
target_include_directories(scenario_node PRIVATE include)
ament_target_dependencies(scenario_node rclcpp std_msgs ros_gz_interfaces)

install(TARGETS min_jerk transport_node scenario_node
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_min_jerk test/test_min_jerk.cpp)
  target_link_libraries(test_min_jerk min_jerk)
endif()

ament_package()
