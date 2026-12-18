cmake_minimum_required(VERSION 3.8)
project(chassis_control)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(damiao_motor_interfaces REQUIRED)
find_package(px4_msgs REQUIRED)
find_package(rclcpp REQUIRED)

add_executable(mecanum_chassis_node src/mecanum_chassis_node.cpp)
target_include_directories(mecanum_chassis_node PRIVATE include)
ament_target_dependencies(mecanum_chassis_node
  damiao_motor_interfaces
  px4_msgs
  rclcpp
)

add_executable(motor_enable_test_node src/motor_enable_test_node.cpp)
ament_target_dependencies(motor_enable_test_node
  damiao_motor_interfaces
  px4_msgs
  rclcpp
)

install(TARGETS mecanum_chassis_node motor_enable_test_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
