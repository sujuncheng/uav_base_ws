cmake_minimum_required(VERSION 3.0.2)
project(uav_servo)

find_package(catkin REQUIRED COMPONENTS
  rospy
  geometry_msgs
  std_msgs
)

catkin_package()

catkin_install_python(PROGRAMS
  scripts/servo_test_3ch.py
  scripts/servo_test_6ch.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)
