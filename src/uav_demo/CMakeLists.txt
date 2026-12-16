cmake_minimum_required(VERSION 3.0.2)
project(uav_demo)

add_compile_options(-std=c++14)

find_package(catkin REQUIRED COMPONENTS
  uav_client
  roscpp
  xmlrpcpp
  rospy
  std_msgs
  std_srvs
  geometry_msgs
)

catkin_package()

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

include_directories(
  ${catkin_INCLUDE_DIRS}
)

add_executable(waypoint_demo_cpp src/waypoint_demo.cpp)
add_dependencies(waypoint_demo_cpp ${catkin_EXPORTED_TARGETS})
target_link_libraries(waypoint_demo_cpp ${catkin_LIBRARIES})

catkin_install_python(PROGRAMS
  scripts/waypoint_demo.py scripts/run_mission.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(TARGETS waypoint_demo_cpp
  RUNTIME DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)
install(DIRECTORY launch config
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)
