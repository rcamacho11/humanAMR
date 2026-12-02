cmake_minimum_required(VERSION 3.8)
project(amr_patrol)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
  set(CMAKE_CXX_STANDARD_REQUIRED ON)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)

# ---------------------------------------------------------------------------
# Core algorithms: plain C++, no ROS dependencies, unit tested below.
# ---------------------------------------------------------------------------
add_library(${PROJECT_NAME}_core
  src/grid_map.cpp
  src/map_change_detector.cpp
  src/human_tracker.cpp
  src/coverage_planner.cpp
)
target_include_directories(${PROJECT_NAME}_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

# ---------------------------------------------------------------------------
# ROS 2 nodes
# ---------------------------------------------------------------------------
add_executable(human_detector src/human_detector.cpp)
target_link_libraries(human_detector ${PROJECT_NAME}_core)
ament_target_dependencies(human_detector
  rclcpp geometry_msgs nav_msgs sensor_msgs visualization_msgs
  tf2 tf2_ros tf2_geometry_msgs
)

add_executable(patrol src/patrol_node.cpp)
target_link_libraries(patrol ${PROJECT_NAME}_core)
ament_target_dependencies(patrol
  rclcpp rclcpp_action geometry_msgs nav_msgs nav2_msgs visualization_msgs
  tf2 tf2_ros
)

install(TARGETS human_detector patrol
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY config launch rviz
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_${PROJECT_NAME}
    test/test_grid_map.cpp
    test/test_map_change_detector.cpp
    test/test_human_tracker.cpp
    test/test_coverage_planner.cpp
  )
  target_link_libraries(test_${PROJECT_NAME} ${PROJECT_NAME}_core)
endif()

ament_package()
