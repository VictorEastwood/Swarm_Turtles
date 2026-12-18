cmake_minimum_required(VERSION 3.8)
project(data_logger)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(nlink_interfaces REQUIRED)
find_package(robot_interfaces REQUIRED)
find_package(px4_msgs REQUIRED)
find_package(Threads REQUIRED)

# Find SQLite3
find_package(PkgConfig REQUIRED)
pkg_check_modules(SQLITE3 sqlite3)

find_package(Qt5 REQUIRED COMPONENTS Core)
include_directories(include)

add_executable(gnss_logger_node src/gnss_logger_node.cpp)
add_executable(continuous_logger_node src/continuous_logger_node.cpp)
add_executable(odom_dist_continuous_logger_node src/odom_dist_continuous_logger_node.cpp)
add_executable(collect_local_dataset src/collect_local_dataset.cpp)

# Link SQLite3
target_link_libraries(gnss_logger_node sqlite3)
target_link_libraries(continuous_logger_node sqlite3 Qt5::Core)
target_link_libraries(odom_dist_continuous_logger_node sqlite3 Qt5::Core Threads::Threads)
target_link_libraries(collect_local_dataset sqlite3 Qt5::Core Threads::Threads)
ament_target_dependencies(gnss_logger_node rclcpp px4_msgs)
ament_target_dependencies(continuous_logger_node rclcpp nav_msgs nlink_interfaces px4_msgs)
ament_target_dependencies(odom_dist_continuous_logger_node rclcpp robot_interfaces nlink_interfaces std_msgs)

# Install
install(TARGETS
  gnss_logger_node continuous_logger_node
  odom_dist_continuous_logger_node collect_local_dataset
  DESTINATION lib/${PROJECT_NAME}
)

# Install launch files
install(DIRECTORY
  launch
  DESTINATION share/${PROJECT_NAME}
)
install(DIRECTORY include/ DESTINATION include)
ament_export_include_directories(include)

if(BUILD_TESTING)
  enable_testing()
  add_executable(recording_storage_test test/recording_storage_test.cpp)
  target_link_libraries(recording_storage_test Qt5::Core sqlite3)
  add_test(NAME recording_storage_test COMMAND recording_storage_test)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(recording_nodes test/test_recording_nodes.py
    TIMEOUT 90
    ENV "LOCAL_LOGGER_EXECUTABLE=$<TARGET_FILE:continuous_logger_node>"
        "ODOM_LOGGER_EXECUTABLE=$<TARGET_FILE:odom_dist_continuous_logger_node>"
        "COLLECTOR_EXECUTABLE=$<TARGET_FILE:collect_local_dataset>"
        "ROS_LOCALHOST_ONLY=1" "PYTHONDONTWRITEBYTECODE=1")
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
