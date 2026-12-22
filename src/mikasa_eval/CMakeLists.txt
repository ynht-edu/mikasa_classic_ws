cmake_minimum_required(VERSION 3.16)
project(mikasa_eval)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(ros_gz_interfaces REQUIRED)
find_package(Eigen3 REQUIRED)

add_library(judge src/judge.cpp)
target_include_directories(judge PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(judge PUBLIC Eigen3::Eigen)

add_executable(transport_eval_node src/transport_eval.cpp src/transport_eval_main.cpp)
target_link_libraries(transport_eval_node judge)
ament_target_dependencies(transport_eval_node rclcpp geometry_msgs nav_msgs std_msgs ros_gz_interfaces)

install(TARGETS judge transport_eval_node
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS scripts/metrics.py DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_judge test/test_judge.cpp)
  target_link_libraries(test_judge judge)
endif()

ament_package()
