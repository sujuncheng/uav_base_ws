cmake_minimum_required(VERSION 3.0.2)
project(uav_client)

find_package(catkin REQUIRED COMPONENTS roscpp rospy std_msgs std_srvs geometry_msgs)
catkin_python_setup()
catkin_package(INCLUDE_DIRS include LIBRARIES uav_client
  CATKIN_DEPENDS roscpp rospy std_msgs std_srvs geometry_msgs)

include_directories(include ${catkin_INCLUDE_DIRS})
add_library(uav_client src/waypoints.cpp)
add_dependencies(uav_client ${catkin_EXPORTED_TARGETS})
target_link_libraries(uav_client ${catkin_LIBRARIES})
install(TARGETS uav_client
  ARCHIVE DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION}
  LIBRARY DESTINATION ${CATKIN_PACKAGE_LIB_DESTINATION})
install(DIRECTORY include/${PROJECT_NAME}/ DESTINATION ${CATKIN_PACKAGE_INCLUDE_DESTINATION})
