cmake_minimum_required(VERSION 2.8.3)
project(decomp_util)

add_compile_options(-std=c++14)
add_compile_options(-O3 -Wall)

find_package(catkin REQUIRED)
find_package(Eigen3 REQUIRED)

catkin_package(
  INCLUDE_DIRS include
  LIBRARIES decomp_util
)

include_directories(
  include
  ${catkin_INCLUDE_DIRS}
  ${EIGEN3_INCLUDE_DIRS}
)

add_library(decomp_util
  src/decomp_util_dummy.cpp
)

target_link_libraries(decomp_util
  ${catkin_LIBRARIES}
)

install(TARGETS decomp_util
  ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
)

install(DIRECTORY include/
  DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION}
)
