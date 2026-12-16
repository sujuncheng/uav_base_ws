#include <ros/ros.h>
#include <xmlrpcpp/XmlRpcValue.h>
#include <cmath>
#include <vector>
#include "uav_client/waypoints.hpp"

namespace {
using uav_client::Waypoint;

bool xmlToFiniteDouble(XmlRpc::XmlRpcValue& v, double& out) {
  if (v.getType() == XmlRpc::XmlRpcValue::TypeInt) {
    out = static_cast<double>(static_cast<int>(v));
    return std::isfinite(out);
  }
  if (v.getType() == XmlRpc::XmlRpcValue::TypeDouble) {
    out = static_cast<double>(v);
    return std::isfinite(out);
  }
  return false;
}

bool parseWaypoints(ros::NodeHandle& pnh, std::vector<Waypoint>& out) {
  XmlRpc::XmlRpcValue wp_list;
  if (!pnh.getParam("waypoints", wp_list) || wp_list.getType() != XmlRpc::XmlRpcValue::TypeArray ||
      wp_list.size() == 0) {
    ROS_ERROR("[mission] Parameter ~waypoints is missing, not an array, or empty.");
    return false;
  }

  out.clear();
  out.reserve(wp_list.size());
  for (int i = 0; i < wp_list.size(); ++i) {
    if (wp_list[i].getType() != XmlRpc::XmlRpcValue::TypeArray || wp_list[i].size() < 3 ||
        wp_list[i].size() > 4) {
      ROS_ERROR("[mission] Invalid waypoint at index %d: expected [x, y, z] or [x, y, z, yaw_deg].", i);
      return false;
    }
    Waypoint wp;
    if (!xmlToFiniteDouble(wp_list[i][0], wp.x) || !xmlToFiniteDouble(wp_list[i][1], wp.y) ||
        !xmlToFiniteDouble(wp_list[i][2], wp.z)) {
      ROS_ERROR("[mission] Non-numeric or non-finite x/y/z in waypoint index %d.", i);
      return false;
    }
    if (wp_list[i].size() >= 4) {
      wp.has_yaw = true;
      if (!xmlToFiniteDouble(wp_list[i][3], wp.yaw_deg)) {
        ROS_ERROR("[mission] Non-numeric or non-finite yaw_deg in waypoint index %d.", i);
        return false;
      }
    }
    out.push_back(wp);
  }
  return true;
}

}  // namespace

int main(int argc, char** argv) {
  ros::init(argc, argv, "waypoint_demo_cpp");
  ros::NodeHandle nh, pnh("~");
  uav_client::Options options;
  if ((pnh.hasParam("frame_id") && !pnh.getParam("frame_id", options.frame_id)) ||
      (pnh.hasParam("waypoint_timeout") && !pnh.getParam("waypoint_timeout", options.waypoint_timeout)) ||
      (pnh.hasParam("startup_timeout") && !pnh.getParam("startup_timeout", options.startup_timeout)) ||
      (pnh.hasParam("landing_timeout") && !pnh.getParam("landing_timeout", options.landing_timeout))) {
    ROS_ERROR("[mission] Invalid option type");
    return 1;
  }
  std::vector<Waypoint> waypoints;
  if (!parseWaypoints(pnh, waypoints)) return 1;
  return uav_client::runWaypointsAndLand(nh, waypoints, options) ? 0 : 1;
}
