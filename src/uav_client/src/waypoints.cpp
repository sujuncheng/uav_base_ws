#include "uav_client/waypoints.hpp"
#include <geometry_msgs/PoseStamped.h>
#include <ros/ros.h>
#include <std_msgs/Bool.h>
#include <std_msgs/String.h>
#include <std_msgs/Time.h>
#include <std_srvs/Trigger.h>

#include <cmath>
#include <future>
#include <thread>
#include <string>
#include <vector>

namespace uav_client {
namespace {

struct Feedback {
  bool ready = false;
  ros::Time accepted_stamp, cancelled_stamp, reached_stamp, rejected_stamp;
  std::string ctrl_state;
  ros::SteadyTime status_time, ready_time;
  void acceptedCb(const std_msgs::Time::ConstPtr& msg) { accepted_stamp = msg->data; }
  void cancelledCb(const std_msgs::Time::ConstPtr& msg) { cancelled_stamp = msg->data; }

  void readyCb(const std_msgs::Bool::ConstPtr& msg) {
    ready = msg->data;
    ready_time = ros::SteadyTime::now();
  }
  void reachedCb(const std_msgs::Time::ConstPtr& msg) { reached_stamp = msg->data; }
  void rejectedCb(const std_msgs::Time::ConstPtr& msg) { rejected_stamp = msg->data; }
  void stateCb(const std_msgs::String::ConstPtr& msg) {
    ctrl_state = msg->data;
    status_time = ros::SteadyTime::now();
  }
};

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
    const double half = wp.yaw_deg * (M_PI / 360.0);
    msg.pose.orientation.z = std::sin(half);
    msg.pose.orientation.w = std::cos(half);
  }  // 未指定 yaw 时四元数保持全 0，由 uav_ctrl 自动锁定起飞航向
  return msg;
}

// ROS 1 has no cancellation for an in-flight service call. The operation owns
// all its state. A timeout means "outcome unknown", never retry it here.
template <class Function>
bool bounded(Function function, const ros::SteadyTime& start, double limit) {
  std::packaged_task<bool()> task(std::move(function));
  auto result = task.get_future();
  std::thread thread(std::move(task));
  while (ros::ok() && (ros::SteadyTime::now() - start).toSec() < limit) {
    if (result.wait_for(std::chrono::milliseconds(10)) == std::future_status::ready) {
      thread.join();
      return (ros::SteadyTime::now() - start).toSec() < limit && result.get();
    }
  }
  thread.detach();
  return false;
}
}  // namespace

bool runWaypointsAndLand(ros::NodeHandle nh, const std::vector<Waypoint>& waypoints,
                         const Options& options) {
  const auto& frame_id = options.frame_id;
  const double startup_timeout = options.startup_timeout;
  const double waypoint_timeout = options.waypoint_timeout;
  const double landing_timeout = options.landing_timeout;
  if (waypoints.empty() || (frame_id != "map" && frame_id != "takeoff") ||
      !(waypoint_timeout > 0 && startup_timeout > 0 && landing_timeout > 0) ||
      !std::isfinite(waypoint_timeout + startup_timeout + landing_timeout)) {
    ROS_ERROR("[mission] Invalid waypoints, frame or timeout");
    return false;
  }
  for (const auto& wp : waypoints) {
    if (!std::isfinite(wp.x) || !std::isfinite(wp.y) || !std::isfinite(wp.z) ||
        (wp.has_yaw && !std::isfinite(wp.yaw_deg))) return false;
  }
  Feedback state;
  auto ready_sub = nh.subscribe("/uav_ctrl/ready", 10, &Feedback::readyCb, &state);
  auto state_sub = nh.subscribe("/uav_ctrl/state", 10, &Feedback::stateCb, &state);
  auto accepted_sub = nh.subscribe("/uav_ctrl/accepted_stamp", 10, &Feedback::acceptedCb, &state);
  auto reached_sub = nh.subscribe("/uav_ctrl/reached_stamp", 10, &Feedback::reachedCb, &state);
  auto rejected_sub = nh.subscribe("/uav_ctrl/rejected_stamp", 10, &Feedback::rejectedCb, &state);
  auto cancelled_sub = nh.subscribe("/uav_ctrl/cancelled_stamp", 10, &Feedback::cancelledCb, &state);
  auto goal = nh.advertise<geometry_msgs::PoseStamped>("/uav_ctrl/cmd_pose", 1);
  auto heartbeat = nh.advertise<std_msgs::Time>("/uav_ctrl/goal_heartbeat", 1);
  auto land = nh.serviceClient<std_srvs::Trigger>("/uav_ctrl/land");
  ros::WallRate rate(10);
  auto seconds = [](ros::SteadyTime start) { return (ros::SteadyTime::now() - start).toSec(); };
  auto fresh = [&]() {
    return !state.status_time.isZero() && !state.ready_time.isZero() && seconds(state.status_time) < 1 &&
           seconds(state.ready_time) < 1;
  };
  auto failed = [&]() {
    return state.ctrl_state == "RELEASED" || state.ctrl_state == "DISARMED" || state.ctrl_state == "LAND_FAILED" ||
           state.ctrl_state == "LINK_LOST";
  };
  const auto start = ros::SteadyTime::now();
  ROS_INFO("[mission] Waiting for controller and command connections");
  while (ros::ok()) {
    ros::spinOnce();
    if (failed() || state.ctrl_state == "LANDED" || seconds(start) > startup_timeout) {
      ROS_ERROR("[mission] Controller unavailable (%s)", state.ctrl_state.c_str());
      return false;
    }
    if (fresh() && state.ready && state.ctrl_state == "HOVER" && goal.getNumSubscribers() &&
        heartbeat.getNumSubscribers() && accepted_sub.getNumPublishers() &&
        cancelled_sub.getNumPublishers() && reached_sub.getNumPublishers() && rejected_sub.getNumPublishers())
      break;
    rate.sleep();
  }
  ros::Time prev;
  bool timed_out = false;
  for (size_t i = 0; i < waypoints.size() && !timed_out; ++i) {
    ros::spinOnce();
    if (!ros::ok() || !fresh() || !state.ready ||
        (i == 0 && state.ctrl_state != "HOVER") ||
        (i > 0 && (state.ctrl_state != "POSE_CTRL" || state.cancelled_stamp == prev)))
      return false;
    std_msgs::Time beat;
    beat.data = nextUniqueStamp(prev);
    const auto sent = ros::SteadyTime::now();
    const auto message = makePoseCmd(frame_id, beat.data, waypoints[i]);
    int retries = 0;
    goal.publish(message);
    ROS_INFO("[mission] Waypoint %zu/%zu", i + 1, waypoints.size());
    while (ros::ok()) {
      ros::spinOnce();
      if (!fresh() || !state.ready || state.cancelled_stamp == beat.data || state.rejected_stamp == beat.data ||
          state.ctrl_state == "VEL_CTRL") {
        ROS_ERROR("[mission] Goal cancelled, rejected or interrupted (%s)", state.ctrl_state.c_str());
        return false;  // 控制器独立处置，不能因退出而请求抢权
      }
      heartbeat.publish(beat);
      if (state.accepted_stamp != beat.data) {
        if (retries < 2 && seconds(sent) >= (retries + 1) * 0.3 && seconds(sent) < 0.9 &&
            seconds(sent) < waypoint_timeout && state.ctrl_state == "HOVER") {
          ++retries;
          goal.publish(message);
        }
        if (seconds(sent) > 2.0) {
          ROS_ERROR("[mission] No goal acceptance");
          return false;
        }
      } else if (state.reached_stamp == beat.data && state.ctrl_state == "POSE_CTRL") {
        ROS_INFO("[mission] Reached waypoint %zu/%zu", i + 1, waypoints.size());
        break;
      }
      if (seconds(sent) > waypoint_timeout) {
        ROS_ERROR("[mission] Waypoint timeout");
        if (state.accepted_stamp != beat.data) return false;
        timed_out = true;
        break;
      }
      rate.sleep();
    }
  }
  const auto request = ros::SteadyTime::now();
  const double discovery = std::min(2.0, landing_timeout);
  if (!ros::ok() || !bounded([land, discovery]() mutable {
        return land.waitForExistence(ros::Duration(discovery));
      }, request, discovery)) return false;
  ros::spinOnce();
  if (!ros::ok() || !fresh() || !state.ready || state.ctrl_state != "POSE_CTRL" ||
      state.cancelled_stamp == prev) return false;
  const double response_limit = std::min(landing_timeout, seconds(request) + 2.0);
  if (!bounded([land, request, response_limit]() mutable {
        std_srvs::Trigger srv;
        return ros::ok() && (ros::SteadyTime::now() - request).toSec() < response_limit &&
               land.call(srv) && srv.response.success;
      }, request, response_limit)) {
    ROS_ERROR("[mission] Landing request rejected or unconfirmed. Check controller status.");
    return false;
  }
  while (ros::ok() && seconds(request) < landing_timeout) {
    ros::spinOnce();
    if (!fresh() || failed()) break;
    if (state.ctrl_state == "LANDED") return !timed_out && seconds(request) < landing_timeout;
    rate.sleep();
  }
  ROS_ERROR("[mission] Landing unconfirmed (%s)", state.ctrl_state.c_str());
  return false;
}

}  // namespace uav_client
