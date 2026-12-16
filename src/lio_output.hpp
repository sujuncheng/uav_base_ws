#pragma once

#include <boost/filesystem.hpp>
#include <cstdlib>
#include <string>

// Both algorithms open files before ros::init. Keep devel paths compatible with
// existing calibration workflows, but never write install output into a build host's tree.
inline const std::string& lioOutputRoot() {
  static const std::string root = [] {
    namespace fs = boost::filesystem;
    const char* data = std::getenv("UAV_DATA_DIR");
    const char* home = std::getenv("HOME");
    const char* ros_home = std::getenv("ROS_HOME");
    fs::path path;
    if (data && *data) {
      path = fs::path(data) / LIO_PACKAGE;
    } else if (fs::read_symlink("/proc/self/exe").string().find(LIO_DEVEL_DIR) == 0) {
      path = LIO_SOURCE_DIR;
    } else {
      path = ros_home && *ros_home ? fs::path(ros_home) : fs::path(home ? home : ".") / ".ros";
      path /= LIO_PACKAGE;
    }
    for (const char* sub : {"Log", "PCD", "result"}) {
      if (std::string(sub) == "result" && std::string(LIO_PACKAGE) != "lidar_imu_init") continue;
      if (!fs::is_directory(path / sub)) fs::create_directories(path / sub);
    }
    return path.string() + "/";
  }();
  return root;
}

#define ROOT_DIR lioOutputRoot()
