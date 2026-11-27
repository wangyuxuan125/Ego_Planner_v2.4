cmake_minimum_required(VERSION 3.0.2)
project(decomp_ros_utils)

set(CMAKE_AUTOMOC ON)
set(CMAKE_INCLUDE_CURRENT_DIR ON)

add_compile_options(-std=c++14)
add_compile_options(-O3 -Wall)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  rviz
  pluginlib
  decomp_ros_msgs
)

find_package(Eigen3 REQUIRED)
find_package(PCL REQUIRED)
find_package(Qt5 REQUIRED COMPONENTS Core Widgets)

catkin_package(
  INCLUDE_DIRS include
  LIBRARIES decomp_ros_utils
  CATKIN_DEPENDS roscpp rviz pluginlib decomp_ros_msgs
)

include_directories(
  include
  ${catkin_INCLUDE_DIRS}
  ${EIGEN3_INCLUDE_DIRS}
  ${PCL_INCLUDE_DIRS}
  ${Qt5Core_INCLUDE_DIRS}
  ${Qt5Widgets_INCLUDE_DIRS}
)

add_definitions(${Qt5Core_DEFINITIONS})
add_definitions(${Qt5Widgets_DEFINITIONS})

set(DECOMP_RVIZ_HEADERS
  src/bound_visual.h
  src/ellipsoid_array_display.h
  src/ellipsoid_array_visual.h
  src/mesh_visual.h
  src/polyhedron_array_display.h
  src/vector_visual.h
)

add_library(decomp_ros_utils
  ${DECOMP_RVIZ_HEADERS}
  src/bound_visual.cpp
  src/ellipsoid_array_display.cpp
  src/ellipsoid_array_visual.cpp
  src/mesh_visual.cpp
  src/polyhedron_array_display.cpp
  src/vector_visual.cpp
)

target_link_libraries(decomp_ros_utils
  ${catkin_LIBRARIES}
  ${PCL_LIBRARIES}
  Qt5::Core
  Qt5::Widgets
)

install(TARGETS decomp_ros_utils
  ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
)

install(DIRECTORY include/${PROJECT_NAME}/
  DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION}
)

install(FILES plugin_description.xml
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)

install(DIRECTORY icons/
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/icons
)