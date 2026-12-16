cmake_minimum_required(VERSION 3.0.2)
project(px4_realsense_bridge)

add_compile_options(-std=c++11)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  std_msgs
  geometry_msgs
  nav_msgs
  tf
  tf2_ros
  mavros
  mavros_extras
  mavros_msgs
)

catkin_package(
  INCLUDE_DIRS include
  CATKIN_DEPENDS roscpp std_msgs geometry_msgs nav_msgs tf tf2_ros mavros mavros_extras mavros_msgs
)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

include_directories(
  include
  ${catkin_INCLUDE_DIRS}
)

add_library(px4_realsense_bridge
  src/nodes/px4_realsense_bridge.cpp
)
add_dependencies(px4_realsense_bridge
  ${${PROJECT_NAME}_EXPORTED_TARGETS}
  ${catkin_EXPORTED_TARGETS}
)
target_link_libraries(px4_realsense_bridge
  ${catkin_LIBRARIES}
)

add_executable(px4_realsense_bridge_node
  src/nodes/px4_realsense_bridge_node.cpp
)
add_dependencies(px4_realsense_bridge_node
  ${${PROJECT_NAME}_EXPORTED_TARGETS}
  ${catkin_EXPORTED_TARGETS}
)
target_link_libraries(px4_realsense_bridge_node
  px4_realsense_bridge
  ${catkin_LIBRARIES}
)

install(TARGETS px4_realsense_bridge px4_realsense_bridge_node
  ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION})
install(DIRECTORY include/ DESTINATION ${CATKIN_GLOBAL_INCLUDE_DESTINATION})
install(DIRECTORY launch resource DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})

install(FILES LICENSE.txt DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION})
