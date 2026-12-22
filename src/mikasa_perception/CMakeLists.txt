cmake_minimum_required(VERSION 3.16)
project(mikasa_perception)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgproc)
find_package(Eigen3 REQUIRED)

add_executable(marker_detector_node src/marker_detector.cpp src/marker_detector_main.cpp)
target_include_directories(marker_detector_node PRIVATE include)
target_link_libraries(marker_detector_node ${OpenCV_LIBS} Eigen3::Eigen)
ament_target_dependencies(marker_detector_node rclcpp sensor_msgs geometry_msgs std_msgs cv_bridge)

install(TARGETS marker_detector_node RUNTIME DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})

ament_package()
