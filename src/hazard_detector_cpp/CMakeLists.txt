
cmake_minimum_required(VERSION 3.8)
project(hazard_detector_cpp)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(cv_bridge REQUIRED)
find_package(OpenCV REQUIRED COMPONENTS core imgproc)

add_executable(hazard_detector_node
  src/hazard_detector_node.cpp
)

target_compile_features(hazard_detector_node PUBLIC cxx_std_17)

ament_target_dependencies(hazard_detector_node
  rclcpp
  sensor_msgs
  std_msgs
  cv_bridge
)

target_include_directories(hazard_detector_node PRIVATE
  ${OpenCV_INCLUDE_DIRS}
)

target_link_libraries(hazard_detector_node
  ${OpenCV_LIBS}
)

install(TARGETS
  hazard_detector_node
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
