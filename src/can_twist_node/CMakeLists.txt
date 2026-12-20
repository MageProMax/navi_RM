cmake_minimum_required(VERSION 3.8)
project(can_twist)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(usb_can_transport REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(rm_interfaces REQUIRED)
find_package(PkgConfig REQUIRED)
pkg_check_modules(LIBUSB REQUIRED libusb-1.0)

include_directories(
  include 
  ${LIBUSB_INCLUDE_DIRS}
)

add_executable(can_twist_node 
  src/can_twist_node.cc 
  src/usb_can_v2.cc
)

target_compile_features(can_twist_node PRIVATE cxx_std_20)

ament_target_dependencies(can_twist_node 
  rclcpp 
  geometry_msgs
  std_msgs
  rm_interfaces
)
target_link_libraries(can_twist_node 
  ${LIBUSB_LIBRARIES}
  usb_can_transport::usb_can_transport
)

install(TARGETS
  can_twist_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include/
)

install(DIRECTORY launch/
  DESTINATION share/${PROJECT_NAME}/launch
)

if(BUILD_TESTING)
  enable_testing()
  add_executable(can_twist_direction_test test/direction_test.cpp src/usb_can_v2.cc)
  target_compile_features(can_twist_direction_test PRIVATE cxx_std_20)
  ament_target_dependencies(can_twist_direction_test rclcpp geometry_msgs std_msgs rm_interfaces)
  target_link_libraries(can_twist_direction_test ${LIBUSB_LIBRARIES} usb_can_transport::usb_can_transport)
  add_test(NAME can_twist_direction_test COMMAND can_twist_direction_test)
  set_tests_properties(can_twist_direction_test PROPERTIES ENVIRONMENT
    "ROS_DOMAIN_ID=194;ROS_LOCALHOST_ONLY=1;ROS_LOG_DIR=/tmp/can_twist_direction_test_logs")
  add_test(NAME can_twist_moving_spin_test COMMAND can_twist_direction_test --moving-spin)
  set_tests_properties(can_twist_moving_spin_test PROPERTIES ENVIRONMENT
    "ROS_DOMAIN_ID=195;ROS_LOCALHOST_ONLY=1;ROS_LOG_DIR=/tmp/can_twist_moving_spin_test_logs")
  add_test(NAME can_twist_continuous_spin_test COMMAND can_twist_direction_test --continuous-spin)
  set_tests_properties(can_twist_continuous_spin_test PROPERTIES ENVIRONMENT
    "ROS_DOMAIN_ID=205;ROS_LOCALHOST_ONLY=1;ROS_LOG_DIR=/tmp/can_twist_continuous_spin_test_logs")
endif()

ament_package()
