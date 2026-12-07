# The board's ROS/RTAB binaries use OpenCV 4.6; its system CMake package selects
# 4.8. Pin only this wrapper build to the existing 4.6 shared libraries.
get_property(opencv_imports DIRECTORY PROPERTY IMPORTED_TARGETS)
add_library(opencv_aruco SHARED IMPORTED)
list(APPEND opencv_imports opencv_aruco)
foreach(component IN LISTS opencv_imports)
  if(component MATCHES "^opencv_")
    set_target_properties(${component} PROPERTIES
      IMPORTED_LOCATION "/usr/lib/${CMAKE_LIBRARY_ARCHITECTURE}/lib${component}.so.406"
      IMPORTED_LOCATION_RELEASE "/usr/lib/${CMAKE_LIBRARY_ARCHITECTURE}/lib${component}.so.406"
      IMPORTED_SONAME "lib${component}.so.406"
      IMPORTED_SONAME_RELEASE "lib${component}.so.406")
  endif()
endforeach()
