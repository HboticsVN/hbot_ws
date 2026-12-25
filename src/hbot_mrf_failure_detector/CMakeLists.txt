cmake_minimum_required(VERSION 3.16)
project(hbot_mrf_failure_detector)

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
find_package(nav_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(rosbag2_cpp QUIET)
find_package(rosbag2_storage QUIET)
find_package(OpenCV REQUIRED COMPONENTS core imgproc imgcodecs)
find_package(yaml-cpp REQUIRED)

# Pure C++17 core library (no ROS dependency)
add_library(mrf_failure_detector_core STATIC
  src/distance_field.cpp
  src/scan_utils.cpp
  src/mrf_failure_detector.cpp
  src/temporal_reliability_filter.cpp
)
target_include_directories(mrf_failure_detector_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
  ${OpenCV_INCLUDE_DIRS}
)
target_link_libraries(mrf_failure_detector_core PUBLIC
  ${OpenCV_LIBS}
  yaml-cpp
)

# ROS 2 online detector node
add_executable(mrf_failure_detector_node
  src/mrf_failure_detector_node.cpp
)
target_link_libraries(mrf_failure_detector_node
  mrf_failure_detector_core
)
ament_target_dependencies(mrf_failure_detector_node
  rclcpp
  nav_msgs
  sensor_msgs
  geometry_msgs
  std_msgs
  visualization_msgs
  tf2
  tf2_ros
)

install(TARGETS
  mrf_failure_detector_core
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(TARGETS
  mrf_failure_detector_node
  DESTINATION lib/${PROJECT_NAME}
)

if(rosbag2_cpp_FOUND AND rosbag2_storage_FOUND)
  # Offline Phase 1 rosbag2 evaluator
  add_executable(phase1_bag_evaluator
    src/phase1_bag_evaluator.cpp
  )
  target_link_libraries(phase1_bag_evaluator
    mrf_failure_detector_core
  )
  ament_target_dependencies(phase1_bag_evaluator
    rclcpp
    rosbag2_cpp
    rosbag2_storage
    sensor_msgs
    nav_msgs
  )

  # Offline Phase 2 clutter + temporal reliability evaluator
  add_executable(phase2_clutter_temporal_evaluator
    src/phase2_clutter_temporal_evaluator.cpp
  )
  target_link_libraries(phase2_clutter_temporal_evaluator
    mrf_failure_detector_core
  )
  ament_target_dependencies(phase2_clutter_temporal_evaluator
    rclcpp
    rosbag2_cpp
    rosbag2_storage
    sensor_msgs
    nav_msgs
  )

  install(TARGETS
    phase1_bag_evaluator
    phase2_clutter_temporal_evaluator
    DESTINATION lib/${PROJECT_NAME}
  )
else()
  message(STATUS "rosbag2_cpp not found; building online node only (ARM64/Pi friendly).")
endif()

install(DIRECTORY include/
  DESTINATION include
)

install(DIRECTORY config launch maps rviz worlds
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/generate_house_gt_map.py
  scripts/generate_cluttered_worlds.py
  scripts/house_patrol_driver.py
  scripts/record_house_sim_bag.sh
  scripts/build_house_pbstream.sh
  scripts/odom_to_tf_bridge.py
  scripts/online_phase3_logger.py
  scripts/phase3_scenario_driver.py
  scripts/run_phase3_online_benchmark.sh
  scripts/carto_online_driver.py
  scripts/run_carto_online_benchmark.sh
  scripts/analyze_phase1_results.py
  scripts/analyze_phase2_results.py
  scripts/analyze_phase3_results.py
  scripts/analyze_carto_online_results.py
  scripts/generate_summary_case_figures.py
  DESTINATION lib/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/generate_house_gt_map.py
  scripts/generate_cluttered_worlds.py
  scripts/house_patrol_driver.py
  scripts/record_house_sim_bag.sh
  scripts/build_house_pbstream.sh
  scripts/odom_to_tf_bridge.py
  scripts/online_phase3_logger.py
  scripts/phase3_scenario_driver.py
  scripts/run_phase3_online_benchmark.sh
  scripts/carto_online_driver.py
  scripts/run_carto_online_benchmark.sh
  scripts/analyze_phase1_results.py
  scripts/analyze_phase2_results.py
  scripts/analyze_phase3_results.py
  scripts/analyze_carto_online_results.py
  scripts/generate_summary_case_figures.py
  DESTINATION share/${PROJECT_NAME}/scripts
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_mrf_failure_detector test/test_mrf_failure_detector.cpp)
  if(TARGET test_mrf_failure_detector)
    target_link_libraries(test_mrf_failure_detector mrf_failure_detector_core)
  endif()
endif()

ament_package()
