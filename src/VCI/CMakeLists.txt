cmake_minimum_required(VERSION 3.8)
project(vci)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(rosidl_default_generators REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
        "msg/VciPacket.msg"
        "msg/VciSignal.msg"
)

add_executable(telemetry_node
        src/main.cpp
        src/TelemetryNode.cpp
        include/SerialHandler.hpp
        include/TelemetryNode.hpp
        include/SignalMap.hpp
        include/SignalMap.hpp
        src/SignalMap.cpp
)

ament_target_dependencies(telemetry_node
        rclcpp
        std_msgs
)

rosidl_get_typesupport_target(cpp_typesupport_target ${PROJECT_NAME} rosidl_typesupport_cpp)
target_link_libraries(telemetry_node "${cpp_typesupport_target}")

install(TARGETS telemetry_node DESTINATION lib/vci)
target_include_directories(telemetry_node PRIVATE include)

if(BUILD_TESTING)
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