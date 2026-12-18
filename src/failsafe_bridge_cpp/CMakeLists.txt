
cmake_minimum_required(VERSION 3.8)
project(failsafe_bridge_cpp LANGUAGES C CXX)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(mavros_msgs REQUIRED)
find_package(std_msgs REQUIRED)

# Find the Nanopb library installed in the Docker container.
find_library(NANOPB_LIBRARY
  NAMES protobuf-nanopb
  PATHS /usr/lib/aarch64-linux-gnu
)

if(NOT NANOPB_LIBRARY)
  message(FATAL_ERROR "Nanopb library not found")
endif()

# Generated Meshtastic Protobuf C source files.
file(GLOB_RECURSE MESHTASTIC_PROTO_SOURCES
  "${CMAKE_CURRENT_SOURCE_DIR}/include/failsafe_bridge_cpp/meshtastic_proto/*.pb.c"
)

# Exclude device-only protobuf files.
# These contain C++ dependencies and are not needed for the telemetry bridge.
list(FILTER MESHTASTIC_PROTO_SOURCES EXCLUDE REGEX
  ".*/deviceonly(_legacy)?\\.pb\\.c$"
)

add_executable(failsafe_bridge_node
  src/failsafe_bridge_node.cpp
  src/meshtastic_transport.cpp
  ${MESHTASTIC_PROTO_SOURCES}
)

target_include_directories(failsafe_bridge_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include/failsafe_bridge_cpp/meshtastic_proto>
  $<INSTALL_INTERFACE:include>
)

ament_target_dependencies(failsafe_bridge_node
  rclcpp
  sensor_msgs
  mavros_msgs
  std_msgs
)

target_link_libraries(failsafe_bridge_node
  ${NANOPB_LIBRARY}
)

install(TARGETS
  failsafe_bridge_node
  DESTINATION lib/${PROJECT_NAME}
)

install(
  DIRECTORY include/
  DESTINATION include
)

ament_package()
