cmake_minimum_required(VERSION 3.8)
project(relative_localization)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(robot_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(Threads REQUIRED)
# Note: ament_index_python is Python-only, use env var or parameter for package path

# Find SQLite3
find_package(PkgConfig REQUIRED)
pkg_check_modules(SQLITE3 sqlite3)

find_package(Qt5 REQUIRED COMPONENTS Core)

add_library(localization_core STATIC
  src/online_se/localization_runtime.cpp
  src/online_se/factory.cpp
  src/online_se/estimator_2d.cpp
  src/online_se/pair_fit_2d.cpp
  src/online_se/estimator_3d.cpp)
target_include_directories(localization_core PUBLIC $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/src>)
target_link_libraries(localization_core PUBLIC Eigen3::Eigen)

add_executable(initial_relative_pose_solver_node
  src/initial_relative_pose_solver_node.cpp src/io/online_storage.cpp)
ament_target_dependencies(initial_relative_pose_solver_node
  rclcpp robot_interfaces geometry_msgs std_msgs)
target_link_libraries(initial_relative_pose_solver_node localization_core Qt5::Core sqlite3 Threads::Threads)

install(TARGETS initial_relative_pose_solver_node DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  add_executable(test_link_bias_gate test/test_link_bias_gate.cpp)
  target_link_libraries(test_link_bias_gate localization_core)
  add_test(NAME link_bias_gate COMMAND test_link_bias_gate)

  add_executable(test_estimator_3d test/test_estimator_3d.cpp)
  target_link_libraries(test_estimator_3d localization_core)
  add_test(NAME estimator_3d COMMAND test_estimator_3d)

  add_executable(test_shared_runtime test/test_shared_runtime.cpp)
  target_link_libraries(test_shared_runtime localization_core)
  add_test(NAME shared_runtime COMMAND test_shared_runtime)

  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(online_localization_nodes test/test_online_nodes.py
    TIMEOUT 80
    ENV "ONLINE_SOLVER=$<TARGET_FILE:initial_relative_pose_solver_node>"
        "ROS_LOCALHOST_ONLY=1" "PYTHONDONTWRITEBYTECODE=1")
  ament_add_pytest_test(online_localization_spatial test/test_online_spatial.py
    TIMEOUT 80
    ENV "ONLINE_SOLVER=$<TARGET_FILE:initial_relative_pose_solver_node>"
        "ROS_LOCALHOST_ONLY=1" "PYTHONDONTWRITEBYTECODE=1")
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()
