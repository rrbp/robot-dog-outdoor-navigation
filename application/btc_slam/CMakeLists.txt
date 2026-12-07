cmake_minimum_required(VERSION 3.16)
project(btc_slam LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2 REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(dog_nav_interfaces REQUIRED)

find_package(Eigen3 REQUIRED)
find_package(PCL REQUIRED COMPONENTS common kdtree io)
find_package(OpenCV REQUIRED)
find_package(Ceres REQUIRED)
find_package(TBB REQUIRED)
find_package(yaml-cpp REQUIRED)
find_package(GTSAM REQUIRED)

find_path(ZSTD_INCLUDE_DIR zstd.h REQUIRED)
find_library(ZSTD_LIBRARY zstd REQUIRED)
find_path(NANOFLANN_INCLUDE_DIR nanoflann.hpp REQUIRED)

add_library(btc_core STATIC
  src/btc_compact_p0.cpp
)
target_include_directories(btc_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include/btc_slam>
  ${EIGEN3_INCLUDE_DIR}
  ${PCL_INCLUDE_DIRS}
  ${OpenCV_INCLUDE_DIRS}
  ${ZSTD_INCLUDE_DIR}
  ${NANOFLANN_INCLUDE_DIR}
  ${GTSAM_INCLUDE_DIR}
)
target_compile_options(btc_core PRIVATE -O3)
target_link_libraries(btc_core
  ${PCL_LIBRARIES}
  ${OpenCV_LIBS}
  Ceres::ceres
  TBB::tbb
  ${ZSTD_LIBRARY}
  yaml-cpp
  gtsam
  pthread
)

add_executable(btc_localization_node
  src/btc_localization_node.cpp
)
target_include_directories(btc_localization_node PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/include
  ${CMAKE_CURRENT_SOURCE_DIR}/include/btc_slam
  ${EIGEN3_INCLUDE_DIR}
  ${PCL_INCLUDE_DIRS}
  ${OpenCV_INCLUDE_DIRS}
  ${ZSTD_INCLUDE_DIR}
  ${NANOFLANN_INCLUDE_DIR}
)
target_compile_options(btc_localization_node PRIVATE -O3)
ament_target_dependencies(btc_localization_node
  rclcpp
  tf2_ros
  tf2
  sensor_msgs
  nav_msgs
  geometry_msgs
  std_msgs
  std_srvs
  dog_nav_interfaces
)
target_link_libraries(btc_localization_node
  btc_core
  ${PCL_LIBRARIES}
  ${OpenCV_LIBS}
  Ceres::ceres
  TBB::tbb
  ${ZSTD_LIBRARY}
  yaml-cpp
  pthread
)

add_executable(btc_mapping_node
  src/btc_mapping_node.cpp
)
target_include_directories(btc_mapping_node PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/include
  ${CMAKE_CURRENT_SOURCE_DIR}/include/btc_slam
  ${EIGEN3_INCLUDE_DIR}
  ${PCL_INCLUDE_DIRS}
  ${OpenCV_INCLUDE_DIRS}
  ${ZSTD_INCLUDE_DIR}
  ${NANOFLANN_INCLUDE_DIR}
  ${GTSAM_INCLUDE_DIR}
)
target_compile_options(btc_mapping_node PRIVATE -O3)
ament_target_dependencies(btc_mapping_node
  rclcpp
  tf2_ros
  tf2
  sensor_msgs
  nav_msgs
  geometry_msgs
  std_msgs
  std_srvs
  dog_nav_interfaces
)
target_link_libraries(btc_mapping_node
  btc_core
  ${PCL_LIBRARIES}
  ${OpenCV_LIBS}
  Ceres::ceres
  TBB::tbb
  ${ZSTD_LIBRARY}
  yaml-cpp
  gtsam
  pthread
)

install(TARGETS
  btc_localization_node
  btc_mapping_node
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY config
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
