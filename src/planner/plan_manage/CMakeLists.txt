cmake_minimum_required(VERSION 2.8.3)
project(ego_planner)

set(CMAKE_BUILD_TYPE "Release")
ADD_COMPILE_OPTIONS(-std=c++11 )
ADD_COMPILE_OPTIONS(-std=c++14 )
set(CMAKE_CXX_FLAGS_RELEASE "-O3 -Wall -g")

find_package(Eigen3 REQUIRED)
find_package(PCL 1.7 REQUIRED)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  std_msgs
  geometry_msgs
  nav_msgs
  quadrotor_msgs
  plan_env
  path_searching
  traj_opt
  traj_utils
  message_generation
  cv_bridge
  decomp_ros_msgs
  decomp_ros_utils
)

# catkin_package(CATKIN_DEPENDS message_runtime)
catkin_package(
 INCLUDE_DIRS include
 LIBRARIES ego_planner 
 CATKIN_DEPENDS plan_env path_searching traj_opt traj_utils decomp_ros_msgs decomp_ros_utils
#  DEPENDS system_lib
)

# set(MINVO_DIR ${PROJECT_SOURCE_DIR}/../../Utils/minvo)

# include_directories(
#   include
#   SYSTEM
#   ${catkin_INCLUDE_DIRS} ${PROJECT_SOURCE_DIR}/include
#   ${MINVO_DIR}/include 
#   ${EIGEN3_INCLUDE_DIR}   
#   ${PCL_INCLUDE_DIRS}
# )

# add_library(minvo_utils
#   ${MINVO_DIR}/src/minvo_utils.cpp
# )
# target_include_directories(minvo_utils PUBLIC
#   ${MINVO_DIR}/include
# )

# target_link_libraries(minvo_utils
#   ${catkin_LIBRARIES}
# )
# target_link_libraries(minvo_utils Eigen3::Eigen)

add_executable(ego_planner_node
  src/ego_planner_node.cpp 
  src/ego_replan_fsm.cpp
  src/planner_manager.cpp
  )
target_include_directories(ego_planner_node PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/include
  ${catkin_INCLUDE_DIRS}
  # ${MINVO_DIR}/include
)
target_link_libraries(ego_planner_node 
  # minvo_utils 
  ${catkin_LIBRARIES}
  traj_opt
  # /lib/x86_64-linux-gnu/libqhull_r.so
  )
#add_dependencies(ego_planner_node ${${PROJECT_NAME}_EXPORTED_TARGETS})

add_executable(traj_server src/traj_server.cpp)

target_include_directories(traj_server PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}/include
  ${catkin_INCLUDE_DIRS}
)
target_link_libraries(traj_server 
  ${catkin_LIBRARIES}
  traj_opt
  # /lib/x86_64-linux-gnu/libqhull_r.so
)
# add_dependencies(traj_server ${${PROJECT_NAME}_EXPORTED_TARGETS})


