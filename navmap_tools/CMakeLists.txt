cmake_minimum_required(VERSION 3.16)
project(navmap_tools)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_CXX_STANDARD 23)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(rclcpp REQUIRED)
find_package(navmap_core REQUIRED)
find_package(navmap_ros REQUIRED)
find_package(navmap_ros_interfaces REQUIRED)
find_package(PCL REQUIRED COMPONENTS common io kdtree search)
find_package(yaml-cpp REQUIRED)

# ---------------- Python package + CLI entry point ----------------
ament_python_install_package(${PROJECT_NAME})

install(PROGRAMS
  scripts/navmap_gis_tool
  scripts/navmap_resample
  scripts/navmap_map_builder
  scripts/navmap_map2d_from_pcd
  DESTINATION lib/${PROJECT_NAME}
)

# ---------------- C++ tools ----------------
# Streaming point cloud -> NavMap mesher (several floors, voxel reduction, hole closing)
add_library(navmap_tools_cloud STATIC
  src/pcd_stream.cpp
  src/voxel_cloud.cpp
  src/floor_holes.cpp
  src/cloud_to_navmap.cpp)
set_target_properties(navmap_tools_cloud PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(navmap_tools_cloud PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  ${PCL_INCLUDE_DIRS})
target_link_libraries(navmap_tools_cloud PUBLIC
  navmap_core::navmap_core
  navmap_ros::navmap_ros
  ${navmap_ros_interfaces_TARGETS}
  ${PCL_LIBRARIES}
)

# A StrataSLAM map (its open files) -> NavMap with StrataSLAM's layers
add_library(navmap_tools_strataslam STATIC src/strataslam_import.cpp)
set_target_properties(navmap_tools_strataslam PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_link_libraries(navmap_tools_strataslam PUBLIC navmap_tools_cloud yaml-cpp)

add_executable(strataslam_to_navmap src/strataslam_to_navmap.cpp)
target_link_libraries(strataslam_to_navmap navmap_tools_strataslam)

add_executable(pointcloud_to_navmap src/pointcloud_to_navmap.cpp)
target_link_libraries(pointcloud_to_navmap navmap_tools_cloud)

add_executable(navmap_publisher src/navmap_publisher.cpp)
target_link_libraries(navmap_publisher
  rclcpp::rclcpp
  navmap_core::navmap_core
  navmap_ros::navmap_ros
  ${navmap_ros_interfaces_TARGETS}
)

add_executable(navmap_simplify src/navmap_simplify.cpp)
target_link_libraries(navmap_simplify
  navmap_core::navmap_core
  navmap_ros::navmap_ros
)

install(TARGETS
  pointcloud_to_navmap
  strataslam_to_navmap
  navmap_publisher
  navmap_simplify
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # Humble's ament_copyright does not recognize the license with the EasyNav line in the header
  if("$ENV{ROS_DISTRO}" STREQUAL "humble")
    list(APPEND AMENT_LINT_AUTO_EXCLUDE ament_cmake_copyright)
  endif()
  ament_lint_auto_find_test_dependencies()

  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_cloud_to_navmap test/test_cloud_to_navmap.cpp)
  target_link_libraries(test_cloud_to_navmap navmap_tools_cloud)
  ament_add_gtest(test_floor_holes test/test_floor_holes.cpp)
  target_link_libraries(test_floor_holes navmap_tools_cloud)
  ament_add_gtest(test_strataslam_import test/test_strataslam_import.cpp)
  target_link_libraries(test_strataslam_import navmap_tools_strataslam)

  find_package(ament_cmake_pytest REQUIRED)
  ament_add_pytest_test(navmap_tools_pytest test
    WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR}
    APPEND_ENV PYTHONPATH=${CMAKE_CURRENT_SOURCE_DIR}
  )
endif()

ament_package()
