cmake_minimum_required(VERSION 3.8)
project(nmea_comms)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(nmea_msgs REQUIRED)

add_library(${PROJECT_NAME}_lib src/rx.cpp src/tx.cpp src/checksum.cpp src/typed_publishers.cpp)
target_include_directories(${PROJECT_NAME}_lib PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(${PROJECT_NAME}_lib rclcpp nmea_msgs)

add_executable(serial_node src/serial_node.cpp)
target_link_libraries(serial_node ${PROJECT_NAME}_lib)
ament_target_dependencies(serial_node rclcpp nmea_msgs)

add_executable(socket_node src/socket_node.cpp)
target_link_libraries(socket_node ${PROJECT_NAME}_lib)
ament_target_dependencies(socket_node rclcpp nmea_msgs)

install(TARGETS ${PROJECT_NAME}_lib
  EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin)

install(TARGETS serial_node socket_node
  DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(launch_testing_ament_cmake REQUIRED)

  find_package(GTest REQUIRED)
  add_executable(test_socket_node test/test_socket_node.cpp)
  target_link_libraries(test_socket_node GTest::gtest)
  ament_target_dependencies(test_socket_node rclcpp nmea_msgs)
  install(TARGETS test_socket_node DESTINATION lib/${PROJECT_NAME})

  add_launch_test(test/socket_node_launch_test.py
    TARGET socket_node_test
    TIMEOUT 120)

  add_launch_test(test/serial_raw_launch_test.py
    TARGET serial_raw_test
    TIMEOUT 60)
endif()

ament_export_include_directories(include)
ament_export_libraries(${PROJECT_NAME}_lib)
ament_export_dependencies(rclcpp nmea_msgs)
ament_export_targets(export_${PROJECT_NAME})
ament_package()
