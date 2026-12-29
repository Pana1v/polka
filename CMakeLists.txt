cmake_minimum_required(VERSION 3.8)
project(polka)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_components REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2_eigen REQUIRED)
find_package(pcl_conversions REQUIRED)
find_package(laser_geometry REQUIRED)
find_package(diagnostic_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(PCL REQUIRED COMPONENTS common filters)
find_package(Eigen3 REQUIRED)

# Not released for Iron (permanently EOL, never got a build - see MAINTAINING.md);
# falls back to plain rclcpp PointCloud2 pub/sub there via POLKA_POINT_CLOUD_TRANSPORT_ENABLED.
find_package(point_cloud_transport QUIET)
if(point_cloud_transport_FOUND)
  add_definitions(-DPOLKA_POINT_CLOUD_TRANSPORT_ENABLED)
  message(STATUS "polka: point_cloud_transport found, PointCloud2 pub/sub uses it")
else()
  message(STATUS "polka: point_cloud_transport not found, falling back to plain rclcpp pub/sub")
endif()

option(WITH_CUDA "Enable CUDA acceleration" ON)
if(WITH_CUDA)
  include(CheckLanguage)
  check_language(CUDA)
  if(CMAKE_CUDA_COMPILER)
    enable_language(CUDA)
    set(CMAKE_CUDA_STANDARD 17)
    set(CMAKE_CUDA_STANDARD_REQUIRED ON)
    set(CMAKE_CUDA_ARCHITECTURES "75;86;87;89;89-virtual")
    find_package(CUDAToolkit REQUIRED)
    add_definitions(-DPOLKA_CUDA_ENABLED)
    message(STATUS "polka: CUDA enabled (sm_75, sm_86, sm_87, sm_89 + PTX)")
    # ROS 2 Lyrical+ native GPU buffers (rosidl::Buffer, CUDA backend) for
    # outputs.cloud.gpu_buffer. Deliberately not in package.xml: it pulls in the
    # CUDA toolkit, and build farm binaries are CPU-only.
    find_package(cuda_buffer QUIET)
    if(cuda_buffer_FOUND)
      add_definitions(-DPOLKA_CUDA_BUFFER_ENABLED)
      message(STATUS "polka: cuda_buffer found, outputs.cloud.gpu_buffer available")
    endif()
  else()
    message(STATUS "polka: CUDA not found, CPU-only build")
    set(WITH_CUDA OFF)
  endif()
endif()

include_directories(include ${PCL_INCLUDE_DIRS} ${EIGEN3_INCLUDE_DIRS})

set(POLKA_CORE_SOURCES
  src/cloud_codec.cpp
  src/config_loader.cpp
  src/diag/drift_tracker.cpp
  src/diag/diagnostics_reporter.cpp
  src/imu_buffer.cpp
  src/gyro_bias.cpp
  src/odom_buffer.cpp
  src/filters/range_filter.cpp
  src/filters/angular_filter.cpp
  src/filters/box_filter.cpp
  src/filters/voxel_downsample.cpp
  src/source_adapter.cpp
  src/merge_engine/cpu_merge_engine.cpp
  src/output/output_pipeline.cpp
  src/output/scan_builder.cpp
  src/polka_node.cpp
)

add_library(polka_core SHARED ${POLKA_CORE_SOURCES})
target_include_directories(polka_core PUBLIC
  "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
  "$<INSTALL_INTERFACE:include/${PROJECT_NAME}>"
)
# ament_target_dependencies() was deprecated in Kilted and removed in Rolling/Lyrical.
# Keep the proven macro on distros that still ship it (Humble..Kilted); fall back to
# modern CMake targets on distros where it no longer exists. This keeps a single
# CMakeLists.txt building across every supported distro (see MAINTAINING.md).
if(COMMAND ament_target_dependencies)
  ament_target_dependencies(polka_core
    rclcpp rclcpp_components sensor_msgs
    tf2_ros geometry_msgs tf2_eigen pcl_conversions laser_geometry
    diagnostic_msgs nav_msgs
  )
  if(point_cloud_transport_FOUND)
    ament_target_dependencies(polka_core point_cloud_transport)
  endif()
else()
  target_link_libraries(polka_core
    rclcpp::rclcpp
    rclcpp_components::component
    ${sensor_msgs_TARGETS}
    tf2_ros::tf2_ros
    ${geometry_msgs_TARGETS}
    tf2_eigen::tf2_eigen
    ${pcl_conversions_TARGETS}
    laser_geometry::laser_geometry
    ${diagnostic_msgs_TARGETS}
    ${nav_msgs_TARGETS}
  )
  if(point_cloud_transport_FOUND)
    target_link_libraries(polka_core point_cloud_transport::point_cloud_transport)
  endif()
  # pcl_conversions is header-only on some distros and exports no link target;
  # make sure its headers are on the include path regardless.
  target_include_directories(polka_core PUBLIC ${pcl_conversions_INCLUDE_DIRS})
endif()
target_link_libraries(polka_core ${PCL_LIBRARIES})

if(WITH_CUDA)
  add_library(polka_cuda src/merge_engine/cuda_merge_engine.cu)
  target_include_directories(polka_cuda PUBLIC include ${PCL_INCLUDE_DIRS} ${EIGEN3_INCLUDE_DIRS})
  target_compile_options(polka_cuda PRIVATE $<$<COMPILE_LANGUAGE:CUDA>:--expt-relaxed-constexpr -diag-suppress=20012,20013,20015>)
  # cuda_buffer links the shared runtime; polka must use the same one, since
  # streams and events pass between the two.
  if(cuda_buffer_FOUND)
    target_link_libraries(polka_cuda CUDA::cudart)
  else()
    target_link_libraries(polka_cuda CUDA::cudart_static)
  endif()
  set_target_properties(polka_cuda PROPERTIES
    CUDA_SEPARABLE_COMPILATION OFF
    CUDA_RESOLVE_DEVICE_SYMBOLS ON
    POSITION_INDEPENDENT_CODE ON
  )
  target_link_libraries(polka_core polka_cuda)
  if(cuda_buffer_FOUND)
    # cuda_buffer's headers call the driver API inline.
    target_link_libraries(polka_core cuda_buffer::cuda_buffer CUDA::cuda_driver)
  endif()
endif()

rclcpp_components_register_nodes(polka_core "polka::PolkaNode")

add_executable(polka_node src/main.cpp)
target_link_libraries(polka_node polka_core)

install(TARGETS polka_core ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
if(WITH_CUDA)
  install(TARGETS polka_cuda ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
endif()
install(TARGETS polka_node RUNTIME DESTINATION lib/${PROJECT_NAME})
install(PROGRAMS scripts/polka_monitor DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
install(DIRECTORY config/ DESTINATION share/${PROJECT_NAME}/config)
install(DIRECTORY launch/ DESTINATION share/${PROJECT_NAME}/launch)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  set(ament_cmake_copyright_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_gtest REQUIRED)
  foreach(test_name
      test_drift_tracker
      test_gyro_bias
      test_stat_counters
      test_cloud_codec
      test_voxel_downsample
      test_config_preview
      test_ouster_timestamps
      test_point_time_decoder
      test_runtime_reconfigure
      test_deskew)
    ament_add_gtest(${test_name} test/${test_name}.cpp)
    target_link_libraries(${test_name} polka_core)
  endforeach()

  if(WITH_CUDA)
    ament_add_gtest(test_cuda_range_filter test/test_cuda_range_filter.cpp)
    target_link_libraries(test_cuda_range_filter polka_core)
    ament_add_gtest(test_cuda_pack test/test_cuda_pack.cpp)
    target_link_libraries(test_cuda_pack polka_core)
  endif()

  # test_deskew replays a real bag fragment (test/data/airy_turn.mcap).
  find_package(rosbag2_cpp REQUIRED)
  find_package(tf2_msgs REQUIRED)
  target_compile_definitions(test_deskew PRIVATE
    POLKA_TEST_DATA="${CMAKE_CURRENT_SOURCE_DIR}/test/data")
  if(COMMAND ament_target_dependencies)
    ament_target_dependencies(test_deskew rosbag2_cpp tf2_msgs nav_msgs)
  else()
    target_link_libraries(test_deskew
      rosbag2_cpp::rosbag2_cpp ${tf2_msgs_TARGETS} ${nav_msgs_TARGETS})
  endif()
endif()

ament_package()
