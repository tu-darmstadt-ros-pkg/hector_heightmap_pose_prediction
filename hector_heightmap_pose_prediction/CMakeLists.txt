cmake_minimum_required(VERSION 3.16)
project(hector_heightmap_pose_prediction VERSION 1.0.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(eigen3_cmake_module REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(hector_math REQUIRED)
find_package(hector_math_ros REQUIRED)
find_package(hector_pose_prediction_interface REQUIRED)
find_package(hector_stability_metrics REQUIRED)
find_package(map_bag REQUIRED)
find_package(urdf REQUIRED)

###########
## Build ##
###########

add_library(${PROJECT_NAME} INTERFACE)
target_include_directories(${PROJECT_NAME} INTERFACE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(${PROJECT_NAME} INTERFACE
  Eigen3::Eigen
  hector_math::hector_math
  hector_math_ros::hector_math_ros
  hector_pose_prediction_interface::hector_pose_prediction_interface
  hector_stability_metrics::hector_stability_metrics
  map_bag::map_bag
  urdf::urdf
)

# Optional test viewer node
find_package(ament_index_cpp QUIET)
find_package(geometry_msgs QUIET)
find_package(map_bag_ros QUIET)
find_package(rclcpp QUIET)
find_package(sensor_msgs QUIET)
find_package(std_msgs QUIET)
find_package(tf2_ros QUIET)
find_package(visualization_msgs QUIET)
if (ament_index_cpp_FOUND AND geometry_msgs_FOUND AND map_bag_ros_FOUND
    AND rclcpp_FOUND AND sensor_msgs_FOUND AND std_msgs_FOUND AND tf2_ros_FOUND AND visualization_msgs_FOUND)
  message(STATUS "All optional dependencies found. pose estimation test viewer will be built!")
  add_executable(view_heightmap_pose_prediction_test_node test/view_heightmap_pose_prediction_test_node.cpp)
  target_link_libraries(view_heightmap_pose_prediction_test_node
    ${PROJECT_NAME}
    ament_index_cpp::ament_index_cpp
    map_bag_ros::map_bag_ros
    rclcpp::rclcpp
    tf2_ros::tf2_ros
    ${geometry_msgs_TARGETS}
    ${sensor_msgs_TARGETS}
    ${std_msgs_TARGETS}
    ${visualization_msgs_TARGETS}
  )

  install(TARGETS view_heightmap_pose_prediction_test_node
    RUNTIME DESTINATION lib/${PROJECT_NAME})
else()
  message(WARNING "Optional dependencies missing. pose estimation test viewer will not be built!")
endif()

###############
## Benchmark ##
###############

option(BUILD_BENCHMARKS "Build benchmarks (compiled with -march=native, not portable)" OFF)
find_package(benchmark QUIET)
if (BUILD_BENCHMARKS AND benchmark_FOUND)
  find_package(ament_index_cpp REQUIRED)

  add_executable(${PROJECT_NAME}_heightmap_generation benchmark/heightmap_generation.cpp)
  target_link_libraries(${PROJECT_NAME}_heightmap_generation
    ${PROJECT_NAME} benchmark::benchmark pthread ament_index_cpp::ament_index_cpp)
  target_compile_options(${PROJECT_NAME}_heightmap_generation PRIVATE -march=native -fno-math-errno)
  set_target_properties(${PROJECT_NAME}_heightmap_generation PROPERTIES
    OUTPUT_NAME benchmark_heightmap_generation PREFIX "")

  add_executable(${PROJECT_NAME}_pose_prediction benchmark/pose_prediction.cpp)
  target_link_libraries(${PROJECT_NAME}_pose_prediction
    ${PROJECT_NAME} benchmark::benchmark pthread ament_index_cpp::ament_index_cpp)
  target_compile_options(${PROJECT_NAME}_pose_prediction PRIVATE -march=native -fno-math-errno)
  set_target_properties(${PROJECT_NAME}_pose_prediction PROPERTIES
    OUTPUT_NAME benchmark_pose_prediction PREFIX "")

  install(TARGETS ${PROJECT_NAME}_heightmap_generation ${PROJECT_NAME}_pose_prediction
    RUNTIME DESTINATION lib/${PROJECT_NAME})
endif()

#############
## Install ##
#############

install(TARGETS ${PROJECT_NAME} EXPORT export_${PROJECT_NAME})

install(DIRECTORY include/${PROJECT_NAME}/ DESTINATION include/${PROJECT_NAME})

install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})

install(DIRECTORY test/urdf test/maps test/rviz DESTINATION share/${PROJECT_NAME}/test)

#############
## Testing ##
#############

if (BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_index_cpp REQUIRED)

  ament_add_gtest(test_pose_prediction test/test_pose_prediction.cpp)
  target_link_libraries(test_pose_prediction ${PROJECT_NAME} ament_index_cpp::ament_index_cpp)
endif()

# Export
ament_export_include_directories(include)
ament_export_dependencies(
  eigen3_cmake_module
  Eigen3
  hector_math
  hector_math_ros
  hector_pose_prediction_interface
  hector_stability_metrics
  map_bag
  urdf
)
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_package()
