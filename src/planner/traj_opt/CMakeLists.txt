cmake_minimum_required(VERSION 2.8.3)
project(traj_opt)

set(CMAKE_BUILD_TYPE "Release")
ADD_COMPILE_OPTIONS(-std=c++11 )
ADD_COMPILE_OPTIONS(-std=c++14 )
set(CMAKE_CXX_FLAGS_RELEASE "-O3 -Wall -g")
# 不让链接器把看似“暂时没用”的库裁掉
set(CMAKE_SHARED_LINKER_FLAGS "${CMAKE_SHARED_LINKER_FLAGS} -Wl,--no-as-needed")

find_package(Eigen3 REQUIRED)
find_package(PCL 1.7 REQUIRED)

find_library(QHULL_R_LIBRARY
  NAMES qhull_r libqhull_r
  PATHS /lib/x86_64-linux-gnu /usr/lib/x86_64-linux-gnu
  NO_DEFAULT_PATH
)

if(NOT QHULL_R_LIBRARY)
  message(FATAL_ERROR "libqhull_r.so not found")
endif()

message(STATUS "QHULL_R_LIBRARY = ${QHULL_R_LIBRARY}")

find_package(catkin REQUIRED COMPONENTS
  roscpp
  rospy
  std_msgs
  visualization_msgs
  plan_env
  cv_bridge
  traj_utils
  path_searching
  decomp_util
)

catkin_package(
 INCLUDE_DIRS include
 LIBRARIES traj_opt minvo_utils
 CATKIN_DEPENDS plan_env decomp_util
)
# catkin_package(
#   INCLUDE_DIRS include
#   LIBRARIES traj_opt minvo_utils
#   CATKIN_DEPENDS roscpp rospy std_msgs visualization_msgs plan_env cv_bridge traj_utils path_searching decomp_util
#   DEPENDS Eigen3 PCL
# )

set(MINVO_DIR ${PROJECT_SOURCE_DIR}/../../Utils/minvo)

include_directories( 
    SYSTEM 
    include 
    ${catkin_INCLUDE_DIRS}
    ${Eigen3_INCLUDE_DIRS} 
    ${PCL_INCLUDE_DIRS}
    # ${QHULL_INCLUDE_DIRS}
    ${MINVO_DIR}/include
)
link_directories(${PCL_LIBRARY_DIRS})

add_library(minvo_utils
  ${MINVO_DIR}/src/minvo_utils.cpp
)
target_include_directories(minvo_utils PUBLIC
  ${MINVO_DIR}/include
)
target_link_libraries(minvo_utils
    ${catkin_LIBRARIES}
    Eigen3::Eigen
)

add_library( traj_opt 
    src/poly_traj_optimizer.cpp 
    src/corridor_generator.cpp
    )
# target_link_libraries( traj_opt
#     ${catkin_LIBRARIES} 
#     )  

# 强制在生成 libtraj_opt.so 时就把未定义符号查干净
set_target_properties(traj_opt PROPERTIES
  LINK_FLAGS "-Wl,--no-undefined"
)
target_link_libraries(traj_opt
  ${catkin_LIBRARIES}
  minvo_utils
  decomp_util
  ${QHULL_R_LIBRARY}
)
# target_link_libraries(traj_opt
#   ${catkin_LIBRARIES}
#   ${PCL_LIBRARIES}
#   minvo_utils
#   decomp_util
#   ${QHULL_R_LIBRARY}
# )
