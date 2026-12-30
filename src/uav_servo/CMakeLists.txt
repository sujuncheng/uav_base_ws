cmake_minimum_required(VERSION 3.0.2)
project(uav_servo)

find_package(catkin REQUIRED COMPONENTS
  rospy
  std_msgs
)

catkin_python_setup()
catkin_package()

catkin_install_python(PROGRAMS
  scripts/servo_test_3ch.py
  scripts/servo_test_6ch.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY launch firmware config
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)
