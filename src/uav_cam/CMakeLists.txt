cmake_minimum_required(VERSION 3.0.2)
project(uav_cam)

find_package(catkin REQUIRED COMPONENTS
  rospy
  sensor_msgs
  geometry_msgs
  cv_bridge
)

catkin_python_setup()
catkin_package()

catkin_install_python(PROGRAMS
  scripts/camera_publisher.py
  scripts/calibrate_camera.py
  DESTINATION ${CATKIN_PACKAGE_BIN_DESTINATION}
)

install(DIRECTORY launch calibration
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}
)

# Only ship defaults. Measured calibration belongs to the individual camera.
install(FILES config/camera.yaml
  DESTINATION ${CATKIN_PACKAGE_SHARE_DESTINATION}/config
)
