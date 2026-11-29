cmake_minimum_required(VERSION 3.8)
project(cc_slam)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(slam_toolbox REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(Boost REQUIRED COMPONENTS serialization)

# The adapter uses the protected, non-lifecycle Humble API. Fail explicitly
# rather than silently compiling against the different lifecycle API.
if(slam_toolbox_VERSION VERSION_LESS "2.6" OR NOT slam_toolbox_VERSION VERSION_LESS "2.7")
  message(FATAL_ERROR "cc_slam supports the slam_toolbox 2.6.x Humble API")
endif()

add_executable(async_slam_node src/async_slam_node.cpp)
target_compile_features(async_slam_node PRIVATE cxx_std_17)
target_include_directories(async_slam_node PRIVATE include ${EIGEN3_INCLUDE_DIRS})
ament_target_dependencies(async_slam_node rclcpp slam_toolbox)
# Humble exports only its RViz plugin as a modern CMake target. Its mapping
# libraries still require explicit linkage when consumed with ament.
foreach(library async_slam_toolbox toolbox_common kartoSlamToolbox)
  find_library(CC_${library} ${library} PATHS "${slam_toolbox_DIR}/../../../lib" REQUIRED)
  target_link_libraries(async_slam_node "${CC_${library}}")
endforeach()
target_link_libraries(async_slam_node Boost::serialization)
install(TARGETS async_slam_node DESTINATION lib/${PROJECT_NAME})
install(FILES README.md DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_motion_gate test/test_motion_gate.cpp)
  target_compile_features(test_motion_gate PRIVATE cxx_std_17)
  target_include_directories(test_motion_gate PRIVATE include)
endif()

ament_package()
