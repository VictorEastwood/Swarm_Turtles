cmake_minimum_required(VERSION 3.8)
project(damiao_motor_driver)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(damiao_motor_interfaces REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(Threads REQUIRED)

add_library(damiao_motor_core
  src/damiao_protocol.cpp
  src/socket_can.cpp
  src/can_device.cpp
)
target_include_directories(damiao_motor_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
target_link_libraries(damiao_motor_core Threads::Threads)

add_executable(damiao_motor_driver_node
  src/damiao_driver_node.cpp
  src/main.cpp
)
target_include_directories(damiao_motor_driver_node PRIVATE include)
target_link_libraries(damiao_motor_driver_node damiao_motor_core)
ament_target_dependencies(damiao_motor_driver_node
  damiao_motor_interfaces
  rclcpp
  std_msgs
)

install(DIRECTORY include/ DESTINATION include)
install(TARGETS damiao_motor_core damiao_motor_driver_node
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION lib/${PROJECT_NAME}
)
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/configure_can.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME configure_can
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_cmake_pytest REQUIRED)
  # The test supplies a datagram socket pair in place of the physical CAN device.
  ament_add_gtest(test_driver
    test/test_driver.cpp
    src/damiao_driver_node.cpp
    src/socket_can.cpp
    src/damiao_protocol.cpp
  )
  target_include_directories(test_driver PRIVATE include)
  ament_target_dependencies(test_driver rclcpp damiao_motor_interfaces std_msgs)
  ament_add_pytest_test(test_configure_can test/test_configure_can.py
    ENV "PYTEST_DISABLE_PLUGIN_AUTOLOAD=1"
  )
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_export_include_directories(include)
ament_export_libraries(damiao_motor_core)
ament_package()
