cmake_minimum_required(VERSION 3.10)
project(hbot_web)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(ament_index_cpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)

find_package(Threads REQUIRED)
find_package(Boost REQUIRED COMPONENTS system)
find_package(nlohmann_json REQUIRED)
find_package(SQLite3 REQUIRED)

# Pure C++ core library (no ROS dependency) — makes unit testing fast & clean
add_library(hbot_web_core STATIC
  src/teleop_watchdog.cpp
  src/map_store.cpp
  src/sys_metrics.cpp
  src/wifi_manager.cpp
  src/launch_manager.cpp
  src/ws_server.cpp
)
target_include_directories(hbot_web_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(hbot_web_core PUBLIC
  Boost::boost
  Boost::system
  nlohmann_json::nlohmann_json
  SQLite::SQLite3
  Threads::Threads
)

# ROS 2 executable: kept named `web_node` for 100% compatibility with base_bringup.launch.py
add_executable(web_node
  src/main.cpp
  src/web_node.cpp
  src/diagnostics_tracker.cpp
)
target_include_directories(web_node PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/include
)
target_link_libraries(web_node
  hbot_web_core
)
ament_target_dependencies(web_node
  rclcpp
  ament_index_cpp
  geometry_msgs
  nav_msgs
  sensor_msgs
  std_msgs
  tf2
  tf2_ros
)

install(TARGETS web_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY web
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/start_mapping.sh
  scripts/start_navigation.sh
  DESTINATION share/${PROJECT_NAME}/scripts
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_hbot_web_core test/test_hbot_web_core.cpp)
  if(TARGET test_hbot_web_core)
    target_link_libraries(test_hbot_web_core hbot_web_core)
  endif()
endif()

ament_package()
