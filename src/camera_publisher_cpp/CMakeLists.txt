
cmake_minimum_required(VERSION 3.8)
project(camera_publisher_cpp)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core videoio)

add_executable(camera_publisher_node
  src/camera_publisher_node.cpp
)

target_compile_features(camera_publisher_node PUBLIC cxx_std_17)

ament_target_dependencies(camera_publisher_node
  rclcpp
  sensor_msgs
  cv_bridge
)

target_include_directories(camera_publisher_node PRIVATE
  ${OpenCV_INCLUDE_DIRS}
)

target_link_libraries(camera_publisher_node
  ${OpenCV_LIBS}
)

install(TARGETS
  camera_publisher_node
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
