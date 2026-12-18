cmake_minimum_required(VERSION 3.8)
project(nlink_parser)

# 明确设置 C++17 标准
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(serial REQUIRED)
find_package(nlink_interfaces REQUIRED)

# 添加 nutils 库
add_library(nutils
  src/utils/protocol_extracter/nprotocol_base.cpp
  src/utils/protocol_extracter/nprotocol_extracter.cpp
  src/utils/nlink_unpack/nlink_utils.c
  src/utils/nlink_unpack/nlink_linktrack_nodeframe0.c
  src/utils/nlink_unpack/nlink_linktrack_nodeframe1.c
  src/utils/nlink_unpack/nlink_linktrack_nodeframe2.c
  src/utils/nlink_unpack/nlink_linktrack_nodeframe3.c
  src/utils/nlink_unpack/nlink_linktrack_nodeframe4.c
  src/utils/nlink_unpack/nlink_linktrack_nodeframe5.c
  src/utils/nlink_unpack/nlink_linktrack_nodeframe6.c
  src/utils/nlink_unpack/nlink_linktrack_tagframe0.c
  src/utils/init_serial.cpp
  src/utils/nlink_protocol.cpp
  src/utils/nutils.cpp
)

target_include_directories(nutils PUBLIC 
  src/utils
  src/utils/nlink_unpack
  src/utils/protocol_extracter
)
target_link_libraries(nutils PUBLIC serial rclcpp::rclcpp)
include_directories(
  include/nlink_parser
)
# 主可执行文件
add_executable(nlink_parser_node 
  src/nlink_parser_node.cpp
  include/nlink_parser/protocols.hpp
  )
ament_target_dependencies(nlink_parser_node rclcpp std_msgs nlink_interfaces serial)
target_link_libraries(nlink_parser_node nutils)


# 添加头文件安装
install(DIRECTORY
  include/
  DESTINATION include/
)

install(TARGETS
  nlink_parser_node
  nutils
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY
  launch
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

ament_package()