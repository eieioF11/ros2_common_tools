cmake_minimum_required(VERSION 3.8)
project(common_utils)

# Default to C99
if(NOT CMAKE_C_STANDARD)
  set(CMAKE_C_STANDARD 99)
endif()

# Default to C++17
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(PCL REQUIRED COMPONENTS common filters features registration segmentation search)
find_package(rclcpp REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_eigen REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(pcl_conversions REQUIRED)

# create library
add_library(${PROJECT_NAME} INTERFACE)

target_include_directories(${PROJECT_NAME} INTERFACE
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

target_link_libraries(${PROJECT_NAME} INTERFACE
  Eigen3::Eigen
  ${PCL_LIBRARIES}
)

ament_target_dependencies(${PROJECT_NAME} INTERFACE
  rclcpp
  std_msgs
  geometry_msgs
  sensor_msgs
  nav_msgs
  visualization_msgs
  tf2
  tf2_eigen
  tf2_geometry_msgs
  tf2_ros
  pcl_conversions
)

# install library
install(
  DIRECTORY   include/
  DESTINATION include
  PATTERN ".git*" EXCLUDE
  PATTERN ".clang-format" EXCLUDE
  PATTERN "template" EXCLUDE
  PATTERN "README.md" EXCLUDE
  PATTERN "LICENSE" EXCLUDE
)

install(
  TARGETS   ${PROJECT_NAME}
  EXPORT    export_${PROJECT_NAME}
  LIBRARY   DESTINATION lib
  ARCHIVE   DESTINATION lib
  RUNTIME   DESTINATION bin
  INCLUDES  DESTINATION include
)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_common_utils
    test/test_common_utils.cpp
    test/test_common_utils_odr.cpp
  )
  target_link_libraries(test_common_utils ${PROJECT_NAME})
endif()

# export ament library
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)
ament_export_dependencies(
  Eigen3
  PCL
  rclcpp
  std_msgs
  geometry_msgs
  sensor_msgs
  nav_msgs
  visualization_msgs
  tf2
  tf2_eigen
  tf2_geometry_msgs
  tf2_ros
  pcl_conversions
)

ament_package()
