/**
 * @file waypoint_demo.cpp
 * @brief 极简上层任务模板（C++ 版，零 MAVROS 样板、零竞态、防越界/卡死死锁）
 *
 * 通过标准 ROS 话题对接底层 uav_ctrl 节点，业务开发只需专注航点、识别与投放：
 *   订阅: /uav_ctrl/ready (Bool), /uav_ctrl/reached_stamp (Time),
 *         /uav_ctrl/rejected_stamp (Time), /uav_ctrl/state (String)
 *   发布: /uav_ctrl/cmd_pose (PoseStamped)  [视觉伺服可发 /uav_ctrl/cmd_vel]
 *   服务: /uav_ctrl/land (Trigger)          [舵机投放可发 /arduino_ros]
 */

#include <cmath>
#include <string>
#include <vector>

#include <geometry_msgs/PoseStamped.h>
#include <ros/ros.h>
#include <std_msgs/Bool.h>
#include <std_msgs/String.h>
#include <std_msgs/Time.h>
#include <std_srvs/Trigger.h>
#include <xmlrpcpp/XmlRpcValue.h>

namespace {

struct Waypoint {
  double x = 0.0;
  double y = 0.0;
  double z = 0.0;
  bool has_yaw = false;
  double yaw_deg = 0.0;
};

bool g_ready = false;
ros::Time g_reached_stamp;
ros::Time g_rejected_stamp;
std::string g_ctrl_state;

void readyCb(const std_msgs::Bool::ConstPtr& msg)         { g_ready = msg->data; }
void reachedCb(const std_msgs::Time::ConstPtr& msg)       { g_reached_stamp = msg->data; }
void rejectedCb(const std_msgs::Time::ConstPtr& msg)      { g_rejected_stamp = msg->data; }
void stateCb(const std_msgs::String::ConstPtr& msg)       { g_ctrl_state = msg->data; }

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
  if (!pnh.getParam("waypoints", wp_list) ||
      wp_list.getType() != XmlRpc::XmlRpcValue::TypeArray || wp_list.size() == 0) {
    ROS_ERROR("[mission] Parameter ~waypoints is missing, not an array, or empty.");
    return false;
  }

  out.clear();
  out.reserve(wp_list.size());
  for (int i = 0; i < wp_list.size(); ++i) {
    if (wp_list[i].getType() != XmlRpc::XmlRpcValue::TypeArray || wp_list[i].size() < 3) {
      ROS_ERROR("[mission] Invalid waypoint at index %d: expected [x, y, z] or [x, y, z, yaw_deg].", i);
      return false;
    }
    Waypoint wp;
    if (!xmlToFiniteDouble(wp_list[i][0], wp.x) ||
        !xmlToFiniteDouble(wp_list[i][1], wp.y) ||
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
  double waypoint_timeout = 45.0;
  bool abort_on_interrupt = true;
  pnh.param<std::string>("frame_id", frame_id, "takeoff");
  pnh.param("waypoint_timeout", waypoint_timeout, 45.0);
  pnh.param("abort_on_interrupt", abort_on_interrupt, true);

  if (!frame_id.empty() && frame_id != "takeoff" && frame_id != "map") {
    ROS_ERROR("[mission] Invalid ~frame_id='%s' (allowed: '', 'takeoff', 'map').", frame_id.c_str());
    return 1;
  }

  std::vector<Waypoint> waypoints;
  if (!parseWaypoints(pnh, waypoints)) {
    return 1;
  }

  ros::Subscriber ready_sub    = nh.subscribe("/uav_ctrl/ready", 10, readyCb);
  ros::Subscriber reached_sub  = nh.subscribe("/uav_ctrl/reached_stamp", 10, reachedCb);
  ros::Subscriber rejected_sub = nh.subscribe("/uav_ctrl/rejected_stamp", 10, rejectedCb);
  ros::Subscriber state_sub    = nh.subscribe("/uav_ctrl/state", 10, stateCb);
  ros::Publisher  pose_pub     = nh.advertise<geometry_msgs::PoseStamped>("/uav_ctrl/cmd_pose", 10);
  ros::ServiceClient land_srv  = nh.serviceClient<std_srvs::Trigger>("/uav_ctrl/land");

  ros::Rate rate(10.0);

  // 1. 等待底层 uav_ctrl 进入 OFFBOARD 就绪状态且订阅已连接
  ROS_INFO("[mission] Loaded %zu waypoints (frame='%s', timeout=%.1fs, abort_on_interrupt=%s). Waiting for /uav_ctrl/ready...",
           waypoints.size(), frame_id.c_str(), waypoint_timeout, abort_on_interrupt ? "true" : "false");
  while (ros::ok() && (!g_ready || pose_pub.getNumSubscribers() == 0)) {
    ros::spinOnce();
    rate.sleep();
  }

  // 2. 依次执行所有航点（零 sleep、时间戳回执防竞态、超时与中断保护防死锁）
  ros::Time prev_stamp(0);
  bool mission_aborted = false;

  for (size_t i = 0; ros::ok() && !mission_aborted && i < waypoints.size(); ++i) {
    const Waypoint& wp = waypoints[i];

    ros::Time cmd_stamp = nextUniqueStamp(prev_stamp);
    ros::Time wp_start_time = ros::Time::now();
    ros::Time last_send_time = wp_start_time;
    ROS_INFO("[mission] Waypoint %zu/%zu -> (%.2f, %.2f, %.2f)", i + 1, waypoints.size(), wp.x, wp.y, wp.z);
    pose_pub.publish(makePoseCmd(frame_id, cmd_stamp, wp));

    bool was_paused = false;
    while (ros::ok()) {
      ros::spinOnce();

      if (g_reached_stamp == cmd_stamp) {
        ROS_INFO("[mission] Reached waypoint %zu/%zu.", i + 1, waypoints.size());
        break;
      }
      if (g_rejected_stamp == cmd_stamp) {
        ROS_ERROR("[mission] Waypoint %zu/%zu REJECTED by uav_ctrl (outside geofence or invalid)! Aborting mission.",
                  i + 1, waypoints.size());
        mission_aborted = true;
        break;
      }
      if (waypoint_timeout > 0.0 && (ros::Time::now() - wp_start_time).toSec() > waypoint_timeout) {
        ROS_ERROR("[mission] Waypoint %zu/%zu TIMED OUT (> %.1f s)! Aborting mission.",
                  i + 1, waypoints.size(), waypoint_timeout);
        mission_aborted = true;
        break;
      }

      if (!g_ready) {
        if (abort_on_interrupt) {
          ROS_WARN("[mission] uav_ctrl interrupted (%s). Aborting mission (will not auto-resume).",
                   g_ctrl_state.c_str());
          mission_aborted = true;
          break;
        }
        was_paused = true;
        ROS_WARN_THROTTLE(2.0, "[mission] uav_ctrl paused (%s), waiting to resume...", g_ctrl_state.c_str());
      } else if (was_paused || (g_ctrl_state == "HOVER" && (ros::Time::now() - last_send_time).toSec() > 1.0)) {
        was_paused = false;
        cmd_stamp = nextUniqueStamp(prev_stamp);
        wp_start_time = ros::Time::now();
        last_send_time = wp_start_time;
        ROS_INFO("[mission] Resending waypoint %zu/%zu.", i + 1, waypoints.size());
        pose_pub.publish(makePoseCmd(frame_id, cmd_stamp, wp));
      }
      rate.sleep();
    }
  }

  // 3. 航点完成或遇越界/超时中止，请求底层安全降落并等待降落/让权完成
  if (ros::ok() && g_ready) {
    ROS_INFO("[mission] %s Calling /uav_ctrl/land...",
             mission_aborted ? "Mission aborted." : "Mission complete.");
    std_srvs::Trigger srv;
    if (land_srv.waitForExistence(ros::Duration(2.0)) && land_srv.call(srv) && srv.response.success) {
      ROS_INFO("[mission] %s Waiting for landing to finish...", srv.response.message.c_str());
      ros::Duration(0.5).sleep();
      while (ros::ok()) {
        ros::spinOnce();
        if (g_ctrl_state != "LANDING" && g_ctrl_state != "FAILSAFE") break;
        rate.sleep();
      }
    } else {
      ROS_WARN("[mission] Failed to call /uav_ctrl/land.");
    }
  }
  return mission_aborted ? 1 : 0;
}
