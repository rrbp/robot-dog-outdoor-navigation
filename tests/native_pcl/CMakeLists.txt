cmake_minimum_required(VERSION 3.16)
project(native_pcl_offline LANGUAGES C CXX)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(grid_map_core REQUIRED)
find_package(grid_map_ros REQUIRED)
find_package(grid_map_pcl REQUIRED)
find_package(PCL REQUIRED COMPONENTS common)

add_executable(run_native_pcl run_native_pcl.cpp)
target_compile_features(run_native_pcl PRIVATE cxx_std_17)
target_include_directories(run_native_pcl PRIVATE ${PCL_INCLUDE_DIRS} ${grid_map_ros_INCLUDE_DIRS})
# Link the installed converter itself, not its broad exported OpenCV dependency list.
# This board's converter uses OpenCV 4.6; its only OpenCV CMake package selects 4.8.
target_link_libraries(run_native_pcl ${PCL_LIBRARIES} "${grid_map_ros_DIR}/../../../lib/libgrid_map_ros.so")
ament_target_dependencies(run_native_pcl rclcpp grid_map_core grid_map_pcl)
