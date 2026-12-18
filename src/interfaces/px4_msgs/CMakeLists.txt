cmake_minimum_required(VERSION 3.5)

project(px4_msgs)

list(INSERT CMAKE_MODULE_PATH 0 "${CMAKE_CURRENT_SOURCE_DIR}/cmake")

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
	add_compile_options(-Wall -Wextra)
endif()

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)

# Only generate the interfaces used by micovio_driver and rtk_driver.
rosidl_generate_interfaces(${PROJECT_NAME}
    "msg/VehicleOdometry.msg"
    "msg/SensorGps.msg"
)

ament_export_dependencies(rosidl_default_runtime)

ament_package()
