#pragma once

#include <ros/node_handle.h>
#include <string>
#include <vector>

namespace uav_client {

struct Waypoint {
  double x = 0.0;
  double y = 0.0;
  double z = 0.0;
  bool has_yaw = false;
  double yaw_deg = 0.0;
};

struct Options {
  std::string frame_id = "map";
  double startup_timeout = 90;
  double waypoint_timeout = 45;
  double landing_timeout = 60;
};

// Blocking, one mission per node. Drives the default callback queue. A successful
// return requires every goal reached and the controller's LANDED confirmation.
bool runWaypointsAndLand(ros::NodeHandle nh, const std::vector<Waypoint>& waypoints,
                         const Options& options = Options{});

}  // namespace uav_client
