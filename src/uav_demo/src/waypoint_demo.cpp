// ROS 航点示例。以同一时间戳确认、有限重试、续约和取消。
#include <geometry_msgs/PoseStamped.h>
#include <ros/ros.h>
#include <std_msgs/Bool.h>
#include <std_msgs/String.h>
#include <std_msgs/Time.h>
#include <std_srvs/Trigger.h>
#include <xmlrpcpp/XmlRpcValue.h>

#include <cmath>
#include <string>
#include <vector>

namespace {

struct Waypoint {
  double x = 0.0;
  double y = 0.0;
  double z = 0.0;
  bool has_yaw = false;
  double yaw_deg = 0.0;
};

bool g_ready = false;
ros::Time g_accepted_stamp, g_cancelled_stamp, g_reached_stamp;
ros::SteadyTime g_status_time, g_ready_time;
void acceptedCb(const std_msgs::Time::ConstPtr& msg) { g_accepted_stamp = msg->data; }
void cancelledCb(const std_msgs::Time::ConstPtr& msg) { g_cancelled_stamp = msg->data; }
ros::Time g_rejected_stamp;
std::string g_ctrl_state;

void readyCb(const std_msgs::Bool::ConstPtr& msg) {
  g_ready = msg->data;
  g_ready_time = ros::SteadyTime::now();
}
void reachedCb(const std_msgs::Time::ConstPtr& msg) { g_reached_stamp = msg->data; }
void rejectedCb(const std_msgs::Time::ConstPtr& msg) { g_rejected_stamp = msg->data; }
void stateCb(const std_msgs::String::ConstPtr& msg) {
  g_ctrl_state = msg->data;
  g_status_time = ros::SteadyTime::now();
}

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

ros::Time nextUniqueStamp(ros::Time& prev_stamp) {
  ros::Time stamp = ros::Time::now();
  if (stamp <= prev_stamp) {
    stamp = prev_stamp + ros::Duration(0, 1);
  }
  prev_stamp = stamp;
  return stamp;
}

geometry_msgs::PoseStamped makePoseCmd(const std::string& frame_id, const ros::Time& stamp,
                                       const Waypoint& wp) {
  geometry_msgs::PoseStamped msg;
  msg.header.stamp = stamp;
  msg.header.frame_id = frame_id;
  msg.pose.position.x = wp.x;
  msg.pose.position.y = wp.y;
  msg.pose.position.z = wp.z;
  if (wp.has_yaw) {
    const double half = wp.yaw_deg * M_PI / 360.0;
    msg.pose.orientation.z = std::sin(half);
    msg.pose.orientation.w = std::cos(half);
  }  // 未指定 yaw 时四元数保持全 0，由 uav_ctrl 自动锁定起飞航向
  return msg;
}

}  // namespace

int main(int argc, char** argv) {
  ros::init(argc, argv, "waypoint_demo_cpp");
  ros::NodeHandle nh;
  ros::NodeHandle pnh("~");

  std::string frame_id;
  double waypoint_timeout, startup_timeout, landing_timeout;
  pnh.param<std::string>("frame_id", frame_id, "map");
  pnh.param("waypoint_timeout", waypoint_timeout, 45.0);
  pnh.param("startup_timeout", startup_timeout, 90.0);
  pnh.param("landing_timeout", landing_timeout, 60.0);
  if ((frame_id != "map" && frame_id != "takeoff") ||
      !(waypoint_timeout > 0 && startup_timeout > 0 && landing_timeout > 0) ||
      !std::isfinite(waypoint_timeout + startup_timeout + landing_timeout)) {
    ROS_ERROR("[mission] Invalid frame or timeout");
    return 1;
  }
  std::vector<Waypoint> waypoints;
  if (!parseWaypoints(pnh, waypoints)) return 1;
  auto ready_sub = nh.subscribe("/uav_ctrl/ready", 10, readyCb);
  auto state_sub = nh.subscribe("/uav_ctrl/state", 10, stateCb);
  auto accepted_sub = nh.subscribe("/uav_ctrl/accepted_stamp", 10, acceptedCb);
  auto reached_sub = nh.subscribe("/uav_ctrl/reached_stamp", 10, reachedCb);
  auto rejected_sub = nh.subscribe("/uav_ctrl/rejected_stamp", 10, rejectedCb);
  auto cancelled_sub = nh.subscribe("/uav_ctrl/cancelled_stamp", 10, cancelledCb);
  auto goal = nh.advertise<geometry_msgs::PoseStamped>("/uav_ctrl/cmd_pose", 1);
  auto heartbeat = nh.advertise<std_msgs::Time>("/uav_ctrl/goal_heartbeat", 1);
  auto land = nh.serviceClient<std_srvs::Trigger>("/uav_ctrl/land");
  ros::WallRate rate(10);
  auto seconds = [](ros::SteadyTime start) { return (ros::SteadyTime::now() - start).toSec(); };
  auto fresh = [&]() {
    return !g_status_time.isZero() && !g_ready_time.isZero() && seconds(g_status_time) < 1 &&
           seconds(g_ready_time) < 1;
  };
  auto failed = []() {
    return g_ctrl_state == "RELEASED" || g_ctrl_state == "DISARMED" || g_ctrl_state == "LAND_FAILED" ||
           g_ctrl_state == "LINK_LOST";
  };
  const auto start = ros::SteadyTime::now();
  ROS_INFO("[mission] Waiting for controller and command connections");
  while (ros::ok()) {
    ros::spinOnce();
    if (failed() || g_ctrl_state == "LANDED" || seconds(start) > startup_timeout) {
      ROS_ERROR("[mission] Controller unavailable (%s)", g_ctrl_state.c_str());
      return 1;
    }
    if (fresh() && g_ready && g_ctrl_state == "HOVER" && goal.getNumSubscribers() &&
        heartbeat.getNumSubscribers() && accepted_sub.getNumPublishers() &&
        cancelled_sub.getNumPublishers() && reached_sub.getNumPublishers() && rejected_sub.getNumPublishers())
      break;
    rate.sleep();
  }
  ros::Time prev;
  bool timed_out = false;
  for (size_t i = 0; i < waypoints.size() && !timed_out; ++i) {
    ros::spinOnce();
    if (!ros::ok() || !fresh() || !g_ready ||
        (i > 0 && (g_ctrl_state != "POSE_CTRL" || g_cancelled_stamp == prev)))
      return 1;
    std_msgs::Time beat;
    beat.data = nextUniqueStamp(prev);
    const auto sent = ros::SteadyTime::now();
    const auto message = makePoseCmd(frame_id, beat.data, waypoints[i]);
    int retries = 0;
    goal.publish(message);
    ROS_INFO("[mission] Waypoint %zu/%zu", i + 1, waypoints.size());
    while (ros::ok()) {
      ros::spinOnce();
      if (!fresh() || !g_ready || g_cancelled_stamp == beat.data || g_rejected_stamp == beat.data ||
          g_ctrl_state == "VEL_CTRL") {
        ROS_ERROR("[mission] Goal cancelled, rejected or interrupted (%s)", g_ctrl_state.c_str());
        return 1;  // 控制器独立处置，不能因退出而请求抢权
      }
      heartbeat.publish(beat);
      if (g_accepted_stamp != beat.data) {
        if (retries < 2 && seconds(sent) >= (retries + 1) * 0.3 && seconds(sent) < 0.9 &&
            seconds(sent) < waypoint_timeout && g_ctrl_state == "HOVER") {
          ++retries;
          goal.publish(message);
        }
        if (seconds(sent) > 2.0) {
          ROS_ERROR("[mission] No goal acceptance");
          return 1;
        }
      } else if (g_reached_stamp == beat.data && g_ctrl_state == "POSE_CTRL") {
        ROS_INFO("[mission] Reached waypoint %zu/%zu", i + 1, waypoints.size());
        break;
      }
      if (seconds(sent) > waypoint_timeout) {
        ROS_ERROR("[mission] Waypoint timeout");
        if (g_accepted_stamp != beat.data) return 1;
        timed_out = true;
        break;
      }
      rate.sleep();
    }
  }
  std_srvs::Trigger srv;
  if (!ros::ok() || !land.waitForExistence(ros::Duration(2))) return 1;
  ros::spinOnce();
  if (!fresh() || !g_ready || g_ctrl_state != "POSE_CTRL" || g_cancelled_stamp == prev || !land.call(srv) ||
      !srv.response.success) {
    ROS_ERROR("[mission] Landing not accepted");
    return 1;
  }
  const auto request = ros::SteadyTime::now();
  while (ros::ok() && seconds(request) < landing_timeout) {
    ros::spinOnce();
    if (!fresh() || failed()) break;
    if (g_ctrl_state == "LANDED") return timed_out ? 1 : 0;
    rate.sleep();
  }
  ROS_ERROR("[mission] Landing unconfirmed (%s)", g_ctrl_state.c_str());
  return 1;
}
