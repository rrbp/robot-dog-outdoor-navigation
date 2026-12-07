cmake_minimum_required(VERSION 3.8)
project(dog_nav_bringup)

find_package(ament_cmake REQUIRED)

install(DIRECTORY launch config behavior_trees urdf DESTINATION share/${PROJECT_NAME})

ament_package()
