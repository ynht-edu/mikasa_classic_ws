cmake_minimum_required(VERSION 3.16)
project(mikasa_gz)

find_package(ament_cmake REQUIRED)
find_package(gz-sim8 REQUIRED)
find_package(RapidJSON REQUIRED)

add_library(ArduPilotPlugin SHARED
  plugins/ardupilot_plugin/src/ArduPilotPlugin.cc
  plugins/ardupilot_plugin/src/SocketUDP.cc
  plugins/ardupilot_plugin/src/Util.cc)
target_include_directories(ArduPilotPlugin PRIVATE plugins/ardupilot_plugin/include ${RapidJSON_INCLUDE_DIRS})
target_link_libraries(ArduPilotPlugin PRIVATE gz-sim8::gz-sim8)

install(TARGETS ArduPilotPlugin DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY worlds models templates config params launch DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/run_sitl.sh DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS scripts/static_tf_broadcaster.py DESTINATION lib/${PROJECT_NAME} RENAME static_tf_broadcaster)

ament_package()
