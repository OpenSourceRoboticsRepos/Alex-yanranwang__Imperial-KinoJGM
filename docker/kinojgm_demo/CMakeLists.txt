cmake_minimum_required(VERSION 2.8.3)
project(kinojgm_demo)
set(CMAKE_CXX_STANDARD 14)
set(CMAKE_BUILD_TYPE Release)
set(CMAKE_CXX_FLAGS_RELEASE "-O3 -w")

find_package(Eigen3 REQUIRED)
find_package(PCL REQUIRED)
find_package(catkin REQUIRED COMPONENTS
  roscpp std_msgs geometry_msgs nav_msgs sensor_msgs visualization_msgs trajectory_msgs
  tf pcl_ros cv_bridge mav_msgs occ_grid path_searching decomp_ros_utils decomp_ros_msgs)
catkin_package()

# Upstream planner sources (compiled as-is, unmodified)
set(RP_DIR ${CMAKE_CURRENT_SOURCE_DIR}/../resilient_planner/plan_manage)

include_directories(
  ${RP_DIR}/include
  ${CATKIN_DEVEL_PREFIX}/include
  ${catkin_INCLUDE_DIRS} ${EIGEN3_INCLUDE_DIR} ${PCL_INCLUDE_DIRS})

add_executable(kinojgm_demo_node src/kinojgm_demo_node.cpp ${RP_DIR}/src/kino_solver.cpp)
target_link_libraries(kinojgm_demo_node ${catkin_LIBRARIES} ${PCL_LIBRARIES})
# kino_utils.h includes the generated resilient_planner/kinoRoutePoint.h
add_dependencies(kinojgm_demo_node resilient_planner_generate_messages_cpp ${catkin_EXPORTED_TARGETS})
