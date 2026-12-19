cmake_minimum_required(VERSION 3.8)
project(turtle_observation)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(nlink_interfaces REQUIRED)
find_package(px4_msgs REQUIRED)
find_package(robot_interfaces REQUIRED)

add_executable(turtle_observation_node src/turtle_observation_node.cpp)
target_compile_features(turtle_observation_node PRIVATE cxx_std_17)
target_compile_options(turtle_observation_node PRIVATE -Wall -Wextra -Wpedantic)
ament_target_dependencies(turtle_observation_node
  rclcpp nav_msgs nlink_interfaces px4_msgs robot_interfaces)
install(TARGETS turtle_observation_node DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(turtle_observation test/test_turtle_observation.py
    TIMEOUT 30
    ENV "TURTLE_PUBLISHER=$<TARGET_FILE:turtle_observation_node>"
        "PYTEST_DISABLE_PLUGIN_AUTOLOAD=1" "PYTHONDONTWRITEBYTECODE=1"
        "ROS_LOCALHOST_ONLY=1" "ROS_DOMAIN_ID=94")
endif()

ament_package()
