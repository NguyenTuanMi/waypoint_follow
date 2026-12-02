cmake_minimum_required(VERSION 3.0.2)
project(waypoint_follow)

add_compile_options(-std=c++14 -Wall -Wextra)

find_package(catkin REQUIRED COMPONENTS
  actionlib
  geometry_msgs
  move_base_msgs
  roscpp
  xmlrpcpp
)

catkin_package(
  CATKIN_DEPENDS actionlib geometry_msgs move_base_msgs roscpp xmlrpcpp
)

include_directories(
  include
  ${catkin_INCLUDE_DIRS}
)

add_executable(waypoint_follow_node
  src/waypoint_follow_node.cpp
)
add_dependencies(waypoint_follow_node ${catkin_EXPORTED_TARGETS})
target_link_libraries(waypoint_follow_node ${catkin_LIBRARIES})

install(TARGETS waypoint_follow_node
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY config launch
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)
