cmake_minimum_required(VERSION 3.8)
project(real_bringup)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(nav2_lifecycle_manager REQUIRED)
find_package(nav2_util REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(bondcpp REQUIRED)
find_package(diagnostic_updater REQUIRED)
find_package(nav2_costmap_2d REQUIRED)
find_package(pluginlib REQUIRED)
find_package(nav2_core REQUIRED)
find_package(nav2_navfn_planner REQUIRED)
add_library(continuous_progress_checker SHARED src/continuous_progress_checker.cpp)
target_compile_features(continuous_progress_checker PUBLIC cxx_std_17)
ament_target_dependencies(continuous_progress_checker nav2_core pluginlib)
pluginlib_export_plugin_description_file(nav2_core progress_plugins.xml)
install(TARGETS continuous_progress_checker DESTINATION lib)
add_library(observed_obstacle_layer SHARED src/observed_obstacle_layer.cpp)
target_compile_features(observed_obstacle_layer PUBLIC cxx_std_17)
target_include_directories(observed_obstacle_layer PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(observed_obstacle_layer nav2_costmap_2d pluginlib)
install(TARGETS observed_obstacle_layer DESTINATION lib)
add_library(endpoint_checked_navfn SHARED src/endpoint_checked_navfn.cpp)
target_compile_features(endpoint_checked_navfn PUBLIC cxx_std_17)
ament_target_dependencies(endpoint_checked_navfn nav2_core nav2_navfn_planner pluginlib)
pluginlib_export_plugin_description_file(nav2_core planner_plugins.xml)
install(TARGETS endpoint_checked_navfn DESTINATION lib)
add_library(footprint_update_layer SHARED src/footprint_update_layer.cpp)
target_compile_features(footprint_update_layer PUBLIC cxx_std_17)
target_include_directories(footprint_update_layer PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(footprint_update_layer nav2_costmap_2d pluginlib)
pluginlib_export_plugin_description_file(nav2_costmap_2d costmap_plugins.xml)
install(TARGETS footprint_update_layer DESTINATION lib)
install(DIRECTORY include/ DESTINATION include)
add_executable(lifecycle_manager_resilient src/lifecycle_manager_resilient.cpp)
target_include_directories(lifecycle_manager_resilient PRIVATE ${nav2_lifecycle_manager_INCLUDE_DIRS})
ament_target_dependencies(lifecycle_manager_resilient rclcpp nav2_util nav2_msgs std_srvs bondcpp diagnostic_updater)
install(TARGETS lifecycle_manager_resilient DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  enable_testing()
  find_package(Python3 REQUIRED COMPONENTS Interpreter)
  add_test(NAME dual_lidar_test
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/dual_lidar_test.py)
  set_tests_properties(dual_lidar_test PROPERTIES ENVIRONMENT
    "ROS_DOMAIN_ID=195;ROS_LOCALHOST_ONLY=1;ROS_LOG_DIR=/tmp/nav_dual_lidar_test_logs")
  add_test(NAME stationary_controller_test
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/stationary_controller_test.py)
  set_tests_properties(stationary_controller_test PROPERTIES TIMEOUT 45 ENVIRONMENT
    "ROS_DOMAIN_ID=186;ROS_LOCALHOST_ONLY=1;ROS_LOG_DIR=/tmp/nav_stationary_controller_test_logs")
  add_test(NAME planner_observation_test
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/planner_observation_test.py)
  set_tests_properties(planner_observation_test PROPERTIES TIMEOUT 45 ENVIRONMENT
    "ROS_DOMAIN_ID=188;ROS_LOCALHOST_ONLY=1;ROS_LOG_DIR=/tmp/nav_planner_observation_test_logs")
  add_test(NAME dual_planner_observation_test
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/planner_observation_test.py)
  set_tests_properties(dual_planner_observation_test PROPERTIES TIMEOUT 45 ENVIRONMENT
    "TEST_DUAL=1;ROS_DOMAIN_ID=183;ROS_LOCALHOST_ONLY=1;ROS_LOG_DIR=/tmp/nav_dual_planner_logs")
  add_test(NAME recovery_health_test
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/recovery_health_test.py)
  set_tests_properties(recovery_health_test PROPERTIES TIMEOUT 30 ENVIRONMENT
    "ROS_DOMAIN_ID=190;ROS_LOCALHOST_ONLY=1;ROS_LOG_DIR=/tmp/nav_recovery_health_test_logs")
  add_executable(observed_obstacle_test test/observed_obstacle_test.cpp)
  target_link_libraries(observed_obstacle_test observed_obstacle_layer)
  ament_target_dependencies(observed_obstacle_test nav2_costmap_2d)
  add_test(NAME observed_obstacle_test COMMAND observed_obstacle_test)
  set_tests_properties(observed_obstacle_test PROPERTIES TIMEOUT 30 ENVIRONMENT
    "ROS_DOMAIN_ID=191;ROS_LOCALHOST_ONLY=1;ROS_LOG_DIR=/tmp/nav_observed_obstacle_test_logs")
  add_executable(planner_endpoint_test test/planner_endpoint_test.cpp)
  ament_target_dependencies(planner_endpoint_test nav2_core nav2_navfn_planner pluginlib nav2_costmap_2d)
  add_test(NAME planner_endpoint_test COMMAND planner_endpoint_test)
  set_tests_properties(planner_endpoint_test PROPERTIES TIMEOUT 30 ENVIRONMENT
    "ROS_DOMAIN_ID=192;ROS_LOCALHOST_ONLY=1;ROS_LOG_DIR=/tmp/nav_planner_endpoint_test_logs")
  add_test(NAME ground_filter_test
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/ground_filter_test.py)
  add_test(NAME ground_scan_test
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/ground_scan_test.py)
  set_tests_properties(ground_scan_test PROPERTIES ENVIRONMENT
    "ROS_DOMAIN_ID=196;ROS_LOCALHOST_ONLY=1;ROS_LOG_DIR=/tmp/nav_ground_scan_test_logs")
  add_test(NAME clearing_scan_test
    COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/test/clearing_scan_test.py)
  set_tests_properties(clearing_scan_test PROPERTIES ENVIRONMENT
    "ROS_DOMAIN_ID=198;ROS_LOCALHOST_ONLY=1;ROS_LOG_DIR=/tmp/nav_clearing_scan_test_logs")
  add_executable(footprint_update_test test/footprint_update_test.cpp)
  target_link_libraries(footprint_update_test footprint_update_layer)
  ament_target_dependencies(footprint_update_test nav2_costmap_2d)
  add_test(NAME footprint_update_test COMMAND footprint_update_test)
  set_tests_properties(footprint_update_test PROPERTIES ENVIRONMENT
    "ROS_DOMAIN_ID=197;ROS_LOCALHOST_ONLY=1;ROS_LOG_DIR=/tmp/nav_footprint_update_test_logs")
  find_package(ament_lint_auto REQUIRED)
  # the following line skips the linter which checks for copyrights
  # comment the line when a copyright and license is added to all source files
  set(ament_cmake_copyright_FOUND TRUE)
  # the following line skips cpplint (only works in a git repo)
  # comment the line when this package is in a git repo and when
  # a copyright and license is added to all source files
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()
# Keep the same goal handling and recovery nodes in both profiles.
foreach(tree navigate_to_pose_no_yaw navigate_through_poses_no_yaw)
  set(source_tree "${CMAKE_CURRENT_SOURCE_DIR}/behavior_trees/${tree}.xml")
  set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${source_tree}")
  file(READ "${source_tree}" xml)
  string(REGEX REPLACE [[<RateController hz="[0-9.]+">]] [[<RateController hz="3.0">]] fast_xml "${xml}")
  file(GENERATE OUTPUT "${CMAKE_CURRENT_BINARY_DIR}/fast_${tree}.xml" CONTENT "${fast_xml}")
  install(FILES "${CMAKE_CURRENT_BINARY_DIR}/fast_${tree}.xml" DESTINATION share/${PROJECT_NAME}/behavior_trees)
endforeach()

install(DIRECTORY behavior_trees config launch rviz
DESTINATION share/${PROJECT_NAME})

install(PROGRAMS scripts/robot_geometry.py scripts/ground_filter.py scripts/navigation_recovery.py scripts/accumulated_scan.py scripts/spin_navigation_adapter.py scripts/sim_can_bridge.py scripts/frontier_explorer.py scripts/frontier_planner.py DESTINATION lib/${PROJECT_NAME})

ament_package()
