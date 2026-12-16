cmake_minimum_required(VERSION 3.0.2)
project(uav_ctrl)

add_compile_options(-std=c++14)

find_package(catkin REQUIRED COMPONENTS
  roscpp
  std_msgs
  std_srvs
  geometry_msgs
  nav_msgs
  mavros_msgs
)

catkin_package(
  INCLUDE_DIRS include
  CATKIN_DEPENDS geometry_msgs
)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

include_directories(
  include
  ${catkin_INCLUDE_DIRS}
)

add_executable(uav_ctrl_node src/uav_ctrl_node.cpp)
add_dependencies(uav_ctrl_node ${catkin_EXPORTED_TARGETS})
target_link_libraries(uav_ctrl_node ${catkin_LIBRARIES})

install(TARGETS uav_ctrl_node
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)
install(DIRECTORY include/${PROJECT_NAME}/
  DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION}
)
install(DIRECTORY launch config
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)

if(CATKIN_ENABLE_TESTING)
  catkin_add_gtest(test_uav_ctrl_math test/test_uav_ctrl_math.cpp)
  if(TARGET test_uav_ctrl_math)
    target_link_libraries(test_uav_ctrl_math ${catkin_LIBRARIES})
  endif()
endif()
