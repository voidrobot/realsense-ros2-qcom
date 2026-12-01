# Copyright 2026 voidrobot
# SPDX-License-Identifier: Apache-2.0

cmake_minimum_required(VERSION 3.16)
project(realsense_benchmark LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

option(BUILD_WITH_QIRP "Enable Qualcomm QIRP DMA-BUF Zero-Copy subscription in RealsenseBenchNode" ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)

if(BUILD_WITH_QIRP)
  find_package(qrb_ros_transport_image_type REQUIRED)
  find_package(qrb_ros_transport_point_cloud2_type REQUIRED)
endif()

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/StreamMetrics.msg"
  DEPENDENCIES std_msgs
)

add_library(realsense_benchmark_component SHARED
  src/realsense_bench_node.cpp
)

set(BENCH_DEPS
  rclcpp
  rclcpp_components
  sensor_msgs
  std_msgs
)

if(BUILD_WITH_QIRP)
  list(APPEND BENCH_DEPS
    qrb_ros_transport_image_type
    qrb_ros_transport_point_cloud2_type
  )
  target_compile_definitions(realsense_benchmark_component PRIVATE BUILD_WITH_QIRP=1)
endif()

ament_target_dependencies(realsense_benchmark_component ${BENCH_DEPS})

rosidl_get_typesupport_target(cpp_typesupport_target
  ${PROJECT_NAME} rosidl_typesupport_cpp
)

target_link_libraries(realsense_benchmark_component
  "${cpp_typesupport_target}"
)

rclcpp_components_register_node(realsense_benchmark_component
  PLUGIN "realsense_benchmark::RealsenseBenchNode"
  EXECUTABLE realsense_bench_node
)

install(TARGETS realsense_benchmark_component
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(DIRECTORY config launch
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS
  scripts/bench_unified.py
  scripts/run_benchmark.py
  scripts/tui.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
