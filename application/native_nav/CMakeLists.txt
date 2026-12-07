cmake_minimum_required(VERSION 3.16)
project(native_nav_export LANGUAGES C CXX)

find_package(PkgConfig REQUIRED)
pkg_check_modules(PCL_IO REQUIRED IMPORTED_TARGET pcl_io)
find_package(OpenMP REQUIRED)
find_package(yaml-cpp REQUIRED)
find_path(RTABMAP_INCLUDE_DIR rtabmap/core/DBDriver.h
  PATHS /opt/ros/jazzy/include/rtabmap-0.23 REQUIRED)
find_library(RTABMAP_CORE rtabmap_core
  PATHS /opt/ros/jazzy/lib/${CMAKE_LIBRARY_ARCHITECTURE} REQUIRED)
find_library(RTABMAP_UTILITE rtabmap_utilite
  PATHS /opt/ros/jazzy/lib/${CMAKE_LIBRARY_ARCHITECTURE} REQUIRED)
# Match the installed RTAB library's OpenCV 4.6, not the board's 4.8 CMake package.
find_library(OPENCV_CORE NAMES libopencv_core.so.406
  PATHS /usr/lib/${CMAKE_LIBRARY_ARCHITECTURE} NO_DEFAULT_PATH REQUIRED)

add_executable(export_nav_grid export_nav_grid.cpp)
target_compile_features(export_nav_grid PRIVATE cxx_std_17)
target_include_directories(export_nav_grid PRIVATE ${RTABMAP_INCLUDE_DIR} /usr/include/opencv4)
target_link_libraries(export_nav_grid PRIVATE ${RTABMAP_CORE} ${RTABMAP_UTILITE}
  ${OPENCV_CORE} PkgConfig::PCL_IO OpenMP::OpenMP_CXX yaml-cpp)

add_executable(bind_nav_graph bind_nav_graph.cpp)
target_compile_features(bind_nav_graph PRIVATE cxx_std_17)
target_include_directories(bind_nav_graph PRIVATE ${RTABMAP_INCLUDE_DIR} /usr/include/opencv4)
target_link_libraries(bind_nav_graph PRIVATE ${RTABMAP_CORE} ${RTABMAP_UTILITE}
  ${OPENCV_CORE} PkgConfig::PCL_IO)

add_executable(export_optimized_graph export_optimized_graph.cpp)
target_compile_features(export_optimized_graph PRIVATE cxx_std_17)
target_include_directories(export_optimized_graph PRIVATE ${RTABMAP_INCLUDE_DIR} /usr/include/opencv4)
target_link_libraries(export_optimized_graph PRIVATE ${RTABMAP_CORE} ${RTABMAP_UTILITE}
  ${OPENCV_CORE} PkgConfig::PCL_IO)
