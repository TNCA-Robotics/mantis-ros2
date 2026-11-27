cmake_minimum_required(VERSION 3.16)
project(mantis_description)

if(NOT CMAKE_CONFIGURATION_TYPES AND NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

find_package(ament_cmake REQUIRED)

install(DIRECTORY launch meshes rviz urdf
        DESTINATION share/${PROJECT_NAME}/)

ament_package()
