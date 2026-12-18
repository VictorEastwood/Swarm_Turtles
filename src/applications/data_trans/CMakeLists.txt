cmake_minimum_required(VERSION 3.8)
project(data_trans)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(robot_interfaces REQUIRED)
find_package(nlink_interfaces REQUIRED)
find_package(nlink_parser)

include_directories(
  include/data_trans
)


# 主可执行文件
add_executable(nlink_dt_node 
  src/nlink_dt_node.cpp
  include/data_trans/dt_frame_pack.hpp
  )
target_compile_features(nlink_dt_node PRIVATE cxx_std_17)
ament_target_dependencies(nlink_dt_node 
  rclcpp std_msgs robot_interfaces nlink_interfaces nav_msgs geometry_msgs)


# 添加头文件安装
install(DIRECTORY
  include/
  DESTINATION include/
)

install(TARGETS
  nlink_dt_node

  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY
  launch
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(nlink_dt_timestamps test/test_nlink_dt_timestamps.py
    TIMEOUT 60
    ENV "NLINK_DT_NODE_EXECUTABLE=$<TARGET_FILE:nlink_dt_node>" "ROS_LOCALHOST_ONLY=1")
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

ament_package()
