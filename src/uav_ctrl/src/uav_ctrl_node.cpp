// 飞行执行节点。所有状态变更都在 spinOnce 所在的主线程完成。
#include <geometry_msgs/PoseStamped.h>
#include <geometry_msgs/TwistStamped.h>
#include <mavros_msgs/ExtendedState.h>
#include <mavros_msgs/ParamSet.h>
#include <mavros_msgs/PositionTarget.h>
#include <mavros_msgs/State.h>
#include <nav_msgs/Odometry.h>
#include <ros/ros.h>
#include <std_msgs/Bool.h>
#include <std_msgs/Float64.h>
#include <map>
#include <std_msgs/String.h>
#include <std_msgs/Time.h>
#include <std_srvs/Trigger.h>

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>

#include "freshness.hpp"
#include "touchdown.hpp"
#include "mavros_worker.hpp"
#include "uav_ctrl/uav_ctrl_math.hpp"

namespace {
using uav_ctrl::Sample;
using Worker = uav_ctrl::MavrosWorker;
using Task = Worker::Task;
using PoseEvent = ros::MessageEvent<const geometry_msgs::PoseStamped>;
using VelEvent = ros::MessageEvent<const geometry_msgs::TwistStamped>;

using namespace uav_ctrl::math;

enum class State {
  WAIT_FCU,
  PRE_OFFBOARD,
  WAIT_OFFBOARD,
  HOVER,
  PAUSED,
  POSE_CTRL,
  VEL_CTRL,
  POSE_REF,
  TOUCHDOWN,
  LANDING,
  LAND_FAILED,
  LANDED,
  DISARMED,
  RELEASED,
  LINK_LOST
};

const char* stateName(State state) {
  switch (state) {
    case State::WAIT_FCU:
      return "WAIT_FCU";
    case State::PRE_OFFBOARD:
      return "PRE_OFFBOARD";
    case State::WAIT_OFFBOARD:
      return "WAIT_OFFBOARD";
    case State::PAUSED:
      return "PAUSED";
    case State::HOVER:
      return "HOVER";
    case State::POSE_CTRL:
      return "POSE_CTRL";
    case State::POSE_REF:
      return "POSE_REF";
    case State::VEL_CTRL:
      return "VEL_CTRL";
    case State::TOUCHDOWN:
      return "TOUCHDOWN";
    case State::LANDING:
      return "LANDING";
    case State::LAND_FAILED:
      return "LAND_FAILED";
    case State::LANDED:
      return "LANDED";
    case State::DISARMED:
      return "DISARMED";
    case State::RELEASED:
      return "RELEASED";
    case State::LINK_LOST:
      return "LINK_LOST";
  }
  return "UNKNOWN";
}

class UavBaseController {
 public:
  UavBaseController(ros::NodeHandle& nh, ros::NodeHandle& pnh) : nh_(nh), pnh_(pnh), worker_(nh) {
    loadParams();
    // MAVROS 底层接口
    state_sub_ = nh_.subscribe<mavros_msgs::State>("/mavros/state", 10, &UavBaseController::stateCb, this);
    pose_sub_ = nh_.subscribe<geometry_msgs::PoseStamped>("/mavros/local_position/pose", 10,
                                                          &UavBaseController::poseCb, this);
    if (ext_odom_enabled_) {
      bridge_delay_pub_ = nh_.advertise<std_msgs::Float64>("/uav_ctrl/bridge_delay", 1);
      ext_odom_sub_ =
          nh_.subscribe<nav_msgs::Odometry>(ext_odom_topic_, 10, &UavBaseController::extOdomCb, this);
      forwarded_sub_ = nh_.subscribe<nav_msgs::Odometry>(
          bridge_odom_topic_, 10, &UavBaseController::forwardedCb, this);
      ROS_INFO("[uav_ctrl] External SLAM watchdog ENABLED on %s (timeout=%.2f s)", ext_odom_topic_.c_str(),
               ext_odom_timeout_);
    }
    setpoint_pub_ = nh_.advertise<mavros_msgs::PositionTarget>("/mavros/setpoint_raw/local", 10);

    param_srv_ = nh_.serviceClient<mavros_msgs::ParamSet>("/mavros/param/set");

    // 面向业务层的标准 ROS 接口（零自定义 msg）
    cmd_pose_sub_ = nh_.subscribe("/uav_ctrl/cmd_pose", 1, &UavBaseController::cmdPoseCb, this);
    ref_sub_ = nh_.subscribe("/uav_ctrl/cmd_pose_ref", 1, &UavBaseController::poseRefCb, this);
    touchdown_sub_ = nh_.subscribe("/uav_ctrl/cmd_touchdown", 1, &UavBaseController::touchdownCb, this);
    extended_sub_ = nh_.subscribe("/mavros/extended_state", 5, &UavBaseController::extendedCb, this);
    cmd_vel_sub_ = nh_.subscribe("/uav_ctrl/cmd_vel", 1, &UavBaseController::cmdVelCb, this);
    land_srv_server_ = nh_.advertiseService("/uav_ctrl/land", &UavBaseController::onLandSrv, this);
    hover_srv_server_ = nh_.advertiseService("/uav_ctrl/hover", &UavBaseController::onHoverSrv, this);

    resume_srv_server_ = nh_.advertiseService("/uav_ctrl/resume", &UavBaseController::onResumeSrv, this);
    localization_pub_ = nh_.advertise<std_msgs::String>("/uav_ctrl/localization_status", 1);
    ready_pub_ = nh_.advertise<std_msgs::Bool>("/uav_ctrl/ready", 10);
    arrived_pub_ = nh_.advertise<std_msgs::Bool>("/uav_ctrl/arrived", 10);
    reached_stamp_pub_ = nh_.advertise<std_msgs::Time>("/uav_ctrl/reached_stamp", 10);
    rejected_stamp_pub_ = nh_.advertise<std_msgs::Time>("/uav_ctrl/rejected_stamp", 10);
    state_pub_ = nh_.advertise<std_msgs::String>("/uav_ctrl/state", 10);

    velocity_sub_ =
        nh_.subscribe("/mavros/local_position/velocity_local", 5, &UavBaseController::velocityCb, this);
    heartbeat_sub_ = nh_.subscribe("/uav_ctrl/goal_heartbeat", 2, &UavBaseController::heartbeatCb, this);
    accepted_pub_ = nh_.advertise<std_msgs::Time>("/uav_ctrl/accepted_stamp", 10);
    cancelled_pub_ = nh_.advertise<std_msgs::Time>("/uav_ctrl/cancelled_stamp", 10);
  }

  void spin() {
    ros::Rate rate(control_rate_);
    auto prev = ros::Time::now();
    while (ros::ok()) {
      const auto now = ros::Time::now();
      if (now < prev) {
        // 时间基准改变后以前的授权和观测都作废。
        if (active() || landing())
          finish(State::LINK_LOST);
        else if (waiting())
          transition(State::WAIT_FCU);
        pose_ = odom_ = forwarded_ = paired_ = healthy_ = state_ = speed_ = ref_ = extended_ = touchdown_ref_ = Sample{};
        unmatched_.clear();
        degraded_ = false;
        last_cmd_stamp_ = ros::Time();
      }
      const double elapsed = (now - prev).toSec();
      prev = now;
      if (elapsed > 2.5 / control_rate_) ROS_WARN_THROTTLE(1, "[uav_ctrl] Loop overrun %.3fs", elapsed);
      ros::spinOnce();
      step(clampVal(elapsed, 0.0, 2.0 / control_rate_));
      publishStatus();
      rate.sleep();
    }
  }

 private:
  void loadParams() {
    pnh_.param("if_physical", if_physical_, true);
    pnh_.param("control_rate", control_rate_, 20.0);
    pnh_.param("cruise_speed_xy", cruise_speed_xy_, 0.6);
    pnh_.param("cruise_speed_z", cruise_speed_z_, 0.35);

    double max_yaw_rate_deg = 30.0;
    double yaw_threshold_deg = 8.0;
    pnh_.param("max_yaw_rate_deg", max_yaw_rate_deg, 30.0);
    pnh_.param("yaw_threshold_deg", yaw_threshold_deg, 8.0);

    pnh_.param("max_vel_cmd_xy", max_vel_cmd_xy_, 0.8);
    pnh_.param("max_vel_cmd_z", max_vel_cmd_z_, 0.4);
    pnh_.param("vel_cmd_timeout", vel_cmd_timeout_, 0.5);
    pnh_.param("touchdown_speed_mps", touchdown_speed_, .14);
    pnh_.param("touchdown_contact_mps", touchdown_contact_speed_, .30);
    if (!(touchdown_speed_ >= .05 && touchdown_speed_ <= .30 &&
          touchdown_contact_speed_ >= touchdown_speed_ && touchdown_contact_speed_ <= .40))
      throw std::invalid_argument("Require 0.05 <= touchdown_speed_mps <= 0.30 and speed <= touchdown_contact_mps <= 0.40");

    pnh_.param("max_carrot_dist", max_carrot_dist_, 0.6);
    pnh_.param("threshold_distance", threshold_distance_, 0.2);
    pnh_.param("hold_time", hold_time_, 1.0);

    pnh_.param("relative_xy", relative_xy_, true);
    pnh_.param("relative_z", relative_z_, false);
    pnh_.param("relative_yaw", relative_yaw_, false);
    pnh_.param("lock_takeoff_yaw", lock_takeoff_yaw_, true);

    pnh_.param("pose_timeout", pose_timeout_, 0.5);
    pnh_.param<std::string>("ext_odom_topic", ext_odom_topic_, "/Odometry");
    pnh_.param<std::string>("bridge_odom_topic", bridge_odom_topic_, "/mavros/odometry/out");
    pnh_.param("max_position_variance", max_variance_, 0.1);
    pnh_.param("ext_odom_timeout", ext_odom_timeout_, 0.5);

    pnh_.param("geofence/enable", geofence_.enable, true);
    pnh_.param("geofence/x_min", geofence_.x_min, -10.0);
    pnh_.param("geofence/x_max", geofence_.x_max, 10.0);
    pnh_.param("geofence/y_min", geofence_.y_min, -10.0);
    pnh_.param("geofence/y_max", geofence_.y_max, 10.0);
    pnh_.param("geofence/z_min", geofence_.z_min, -0.5);
    pnh_.param("geofence/z_max", geofence_.z_max, 5.0);

    pnh_.param("if_modify_vel_param", if_modify_vel_param_, false);
    pnh_.param("max_vel_xy", max_vel_xy_, 0.8);
    pnh_.param("max_vel_z", max_vel_z_, 0.5);

    for (double value :
         {control_rate_, cruise_speed_xy_, cruise_speed_z_, max_yaw_rate_deg, yaw_threshold_deg,
          max_vel_cmd_xy_, max_vel_cmd_z_, vel_cmd_timeout_, max_carrot_dist_, threshold_distance_,
          hold_time_, pose_timeout_, ext_odom_timeout_, max_vel_xy_, max_vel_z_})
      if (!std::isfinite(value)) throw std::invalid_argument("Non-finite control parameter");
    control_rate_ = std::max(5.0, control_rate_);
    cruise_speed_xy_ = std::max(0.05, cruise_speed_xy_);
    cruise_speed_z_ = std::max(0.05, cruise_speed_z_);
    max_yaw_rate_ = degToRad(std::max(1.0, max_yaw_rate_deg));
    yaw_threshold_ = degToRad(std::max(1.0, yaw_threshold_deg));
    max_vel_cmd_xy_ = std::max(0.05, max_vel_cmd_xy_);
    max_vel_cmd_z_ = std::max(0.05, max_vel_cmd_z_);
    touchdown_speed_ = std::min(touchdown_speed_, max_vel_cmd_z_);
    touchdown_contact_speed_ = std::min(touchdown_contact_speed_, max_vel_cmd_z_);
    vel_cmd_timeout_ = std::max(0.1, vel_cmd_timeout_);
    max_carrot_dist_ = std::max(0.1, max_carrot_dist_);
    threshold_distance_ = std::max(0.05, threshold_distance_);
    hold_time_ = std::max(0.0, hold_time_);
    pose_timeout_ = std::max(0.1, pose_timeout_);
    ext_odom_timeout_ = std::max(0.1, ext_odom_timeout_);

    bool use_ext_odom;
    pnh_.param("use_ext_odom", use_ext_odom, true);
    pnh_.param("sim_auto_start", auto_start_, false);
    pnh_.param("state_timeout", state_timeout_, 2.5);
    pnh_.param("stamp_tolerance", skew_, 0.1);
    pnh_.param("pose_cmd_timeout", pose_cmd_timeout_, 1.0);
    pnh_.param("goal_heartbeat_timeout", heartbeat_timeout_, 1.0);
    pnh_.param("settle_speed", settle_speed_, 0.12);
    pnh_.param("position_ff_scale", ff_scale_, 0.15);
    pnh_.param("braking_distance", braking_distance_, 0.55);
    ext_odom_enabled_ = if_physical_ && use_ext_odom;
    if (auto_start_ && (if_physical_ || !ros::Time::isSimTime()))
      throw std::invalid_argument("sim_auto_start requires if_physical=false AND /use_sim_time=true");
    if (if_physical_ && ros::Time::isSimTime())
      throw std::invalid_argument("Physical controller refuses /use_sim_time=true");
    for (double value : {state_timeout_, skew_, pose_cmd_timeout_, heartbeat_timeout_, settle_speed_,
                         ff_scale_, braking_distance_, geofence_.x_min, geofence_.x_max, geofence_.y_min,
                         geofence_.y_max, geofence_.z_min, geofence_.z_max})
      if (!std::isfinite(value)) throw std::invalid_argument("Non-finite control setting");
    if (!std::isfinite(max_variance_) || max_variance_ <= 0 || max_variance_ > 0.1 ||
        (ext_odom_enabled_ && (ext_odom_topic_.empty() || bridge_odom_topic_.empty() ||
                               nh_.resolveName(ext_odom_topic_) == nh_.resolveName(bridge_odom_topic_))) ||
        !(state_timeout_ > 0 && skew_ >= 0 && pose_cmd_timeout_ > 0 && heartbeat_timeout_ >= 0 &&
          settle_speed_ > 0 && ff_scale_ >= 0 && ff_scale_ <= 1 && braking_distance_ > 0 &&
          geofence_.x_min < geofence_.x_max && geofence_.y_min < geofence_.y_max &&
          geofence_.z_min < geofence_.z_max))
      throw std::invalid_argument("Invalid timeouts, variance limit, geofence or control settings");
    ROS_INFO("[uav_ctrl] sim_auto_start=%d, ext_odom=%s, goal heartbeat timeout=%.2fs", auto_start_,
             ext_odom_enabled_ ? ext_odom_topic_.c_str() : "off", heartbeat_timeout_);

    ROS_INFO("[uav_ctrl] Initialized (if_physical=%s, v_xy=%.2f, v_z=%.2f m/s, geofence=%s)",
             if_physical_ ? "true" : "false", cruise_speed_xy_, cruise_speed_z_,
             geofence_.enable ? "ON" : "OFF");
  }

  bool active() const {
    return fsm_ == State::PAUSED || fsm_ == State::HOVER || fsm_ == State::POSE_CTRL ||
           fsm_ == State::VEL_CTRL || fsm_ == State::POSE_REF || fsm_ == State::TOUCHDOWN;
  }
  bool waiting() const {
    return fsm_ == State::WAIT_FCU || fsm_ == State::PRE_OFFBOARD || fsm_ == State::WAIT_OFFBOARD;
  }
  bool landing() const { return fsm_ == State::LANDING || fsm_ == State::LAND_FAILED; }
  void transition(State next) {
    if (fsm_ == next) return;
    worker_.permit(Task::NONE);
    ROS_INFO("[uav_ctrl] %s -> %s", stateName(fsm_), stateName(next));
    fsm_ = next;
  }
  bool connected() const { return fcu_state_.connected && state_.remaining(state_timeout_) > 0; }
  bool ownsControl() const { return connected() && fcu_state_.armed && fcu_state_.mode == "OFFBOARD"; }
  bool isMavrosPoseFresh() const { return pose_.remaining(pose_timeout_) > 0; }
  double localizationTime() const {
    double time = pose_.remaining(pose_timeout_);
    if (!ext_odom_enabled_) return time;
    return std::min({time, odom_.remaining(ext_odom_timeout_), forwarded_.remaining(ext_odom_timeout_),
                     healthy_.remaining(ext_odom_timeout_)});
  }
  const char* localizationStatus() const {
    if (!isMavrosPoseFresh()) return "POSE_STALE";
    if (!ext_odom_enabled_) return "POSE_ONLY";
    if (odom_.remaining(ext_odom_timeout_) <= 0) return "SOURCE_STALE";
    if (forwarded_.remaining(ext_odom_timeout_) <= 0) return "BRIDGE_STALE";
    if (paired_.remaining(ext_odom_timeout_) <= 0) return "BRIDGE_UNPAIRED";
    if (degraded_) return "HIGH_VARIANCE";
    return "OK";
  }
  bool withinFence() const {
    const auto& p = cur_pose_.pose.position;
    return geofence_.contains(p.x, p.y, p.z);
  }
  bool canCommand() const {
    return !degraded_ && fsm_ != State::PAUSED && fsm_ != State::TOUCHDOWN && active() &&
           ownsControl() && localizationTime() > 0 && withinFence();
  }
  void lockCurrentAsHover() {
    if (isMavrosPoseFresh()) {
      cmd_x_ = cur_pose_.pose.position.x;
      cmd_y_ = cur_pose_.pose.position.y;
      cmd_z_ = cur_pose_.pose.position.z;
      cmd_yaw_ = quatToYaw(cur_pose_.pose.orientation);
    }
    goal_x_ = cmd_x_;
    goal_y_ = cmd_y_;
    goal_z_ = cmd_z_;
    goal_yaw_ = cmd_yaw_;
  }

  void setPx4FloatParam(const std::string& name, double value) {
    if (!param_srv_.waitForExistence(ros::Duration(1.0))) {
      ROS_WARN("[uav_ctrl] /mavros/param/set unavailable, skipping %s.", name.c_str());
      return;
    }
    mavros_msgs::ParamSet srv;
    srv.request.param_id = name;
    srv.request.value.real = value;
    if (param_srv_.call(srv) && srv.response.success) {
      ROS_INFO("[uav_ctrl] Set PX4 param %s = %.2f", name.c_str(), value);
    } else {
      ROS_WARN("[uav_ctrl] Failed to set PX4 param %s", name.c_str());
    }
  }

  void stateCb(const mavros_msgs::State::ConstPtr& msg) {
    if (!msg->connected) {
      // 即使断连通知缺少有效时间戳也必须立即撤销当前权限。
      worker_.permit(Task::NONE);
      fcu_state_ = *msg;
      if (active() || landing()) finish(State::LINK_LOST);
      return;
    }
    if (!state_.accept(msg->header.stamp, state_timeout_, skew_)) return;
    if (fcu_state_.mode != msg->mode || fcu_state_.armed != msg->armed)
      worker_.permit(Task::NONE);
    fcu_state_ = *msg;
    // 不让同一批回调中的再切入掩盖一次飞手接管。
    if (active() || landing()) checkAuthority();
  }
  void poseCb(const geometry_msgs::PoseStamped::ConstPtr& msg) {
    if (msg->header.frame_id != "map" || !isPoseFinite(msg->pose) || isQuatZero(msg->pose.orientation) ||
        !pose_.accept(msg->header.stamp, pose_timeout_, skew_)) {
      ROS_WARN_THROTTLE(2, "[uav_ctrl] Invalid / delayed map pose");
      return;
    }
    cur_pose_ = *msg;
    if (fsm_ == State::TOUCHDOWN && !nearRest()) {
      touchdown_gate_.withdraw();
      worker_.permit(Task::NONE);
    }
  }
  // Match acquisition stamps in either callback order. Each stream is monotonic.
  void pairOdometry(const nav_msgs::Odometry& msg, bool source) {
    const auto stamp = msg.header.stamp;
    const auto& cov = msg.pose.covariance;
    const bool poor = std::max({cov[0], cov[7], cov[14]}) > max_variance_;
    const auto now = ros::SteadyTime::now();
    auto it = unmatched_.find(stamp);
    if (it == unmatched_.end()) {
      unmatched_[stamp] = {source, poor, now};
      if (unmatched_.size() > 64) unmatched_.erase(unmatched_.begin());
      return;
    }
    const auto first = it->second;
    unmatched_.erase(it);
    const double elapsed = (now - first.receipt).toSec();
    if (first.source == source || elapsed >= ext_odom_timeout_ ||
        !paired_.accept(stamp, ext_odom_timeout_, skew_)) return;
    degraded_ = poor || first.poor;
    if (!degraded_) {
      healthy_ = paired_;
      healthy_.receipt = first.receipt;
    }
    std_msgs::Float64 delay;
    delay.data = source ? -elapsed : elapsed;
    bridge_delay_pub_.publish(delay);
  }
  void extOdomCb(const nav_msgs::Odometry::ConstPtr& msg) {
    if (msg->header.frame_id != "camera_init" || msg->child_frame_id != "body" ||
        !isPoseFinite(msg->pose.pose) || isQuatZero(msg->pose.pose.orientation) ||
        !odom_.accept(msg->header.stamp, ext_odom_timeout_, skew_))
      ROS_WARN_THROTTLE(2, "[uav_ctrl] Invalid / delayed external odometry (expected camera_init -> body)");
    else {
      const auto& cov = msg->pose.covariance;
      for (size_t i = 0; i < cov.size(); ++i)
        if (!std::isfinite(cov[i]) || (i % 7 == 0 && cov[i] < 0)) return;
      pairOdometry(*msg, true);
    }
  }
  void forwardedCb(const nav_msgs::Odometry::ConstPtr& msg) {
    // The bridge preserves the acquisition stamp. Do not refresh on its status heartbeat.
    const auto& cov = msg->pose.covariance;
    for (size_t i = 0; i < cov.size(); ++i)
      if (!std::isfinite(cov[i]) || (i % 7 == 0 && cov[i] < 0)) return;
    if (msg->header.frame_id != "odom" || msg->child_frame_id != "base_link" ||
        !isPoseFinite(msg->pose.pose) || isQuatZero(msg->pose.pose.orientation) ||
        !forwarded_.accept(msg->header.stamp, ext_odom_timeout_, skew_))
      ROS_WARN_THROTTLE(2, "[uav_ctrl] Invalid / delayed bridge output (expected odom -> base_link)");
    else
      pairOdometry(*msg, false);
  }
  void velocityCb(const geometry_msgs::TwistStamped::ConstPtr& msg) {
    if (!isTwistFinite(msg->twist) || !speed_.accept(msg->header.stamp, pose_timeout_, skew_)) return;
    const auto& v = msg->twist.linear;
    actual_speed_ = std::hypot(std::hypot(v.x, v.y), v.z);
    if (fsm_ == State::TOUCHDOWN) {
      // Observe every new velocity sample. A brief bounce must not disappear
      // inside a batch of callbacks between two controller ticks.
      touchdown_gate_.motion((speed_.stamp-touchdown_start_).toSec(),
                             cur_pose_.pose.position.z-touchdown_z_, touchdownErrorXY(),
                             actual_speed_, v.z, levelForTouchdown());
      if (!touchdown_gate_.canDisarm()) worker_.permit(Task::NONE);
    }
  }
  void heartbeatCb(const ros::MessageEvent<const std_msgs::Time>& event) {
    if (fsm_ == State::POSE_CTRL && event.getPublisherName() == owner_ &&
        event.getMessage()->data == active_goal_stamp_)
      last_heartbeat_ = ros::SteadyTime::now();
  }
  static void receipt(const ros::Publisher& pub, ros::Time stamp) {
    if (stamp.isZero()) return;
    std_msgs::Time msg;
    msg.data = stamp;
    pub.publish(msg);
  }
  void cancelGoal() {
    if (fsm_ == State::POSE_CTRL && !reached_ && !active_goal_stamp_.isZero()) {
      cancelled_stamp_ = active_goal_stamp_;
      receipt(cancelled_pub_, cancelled_stamp_);
    }
    owner_.clear();
    active_goal_stamp_ = ros::Time();
    arrived_confirmed_ = arrived_timing_ = reached_ = false;
  }
  void hover() {
    cancelGoal();
    lockCurrentAsHover();
    transition(State::HOVER);
  }
  void finish(State next) {
    cancelGoal();
    transition(next);
  }
  void rejectGoal(ros::Time stamp, const char* why) {
    ROS_WARN("[uav_ctrl] Rejected goal: %s", why);
    last_rejected_stamp_ = stamp;
    receipt(rejected_stamp_pub_, stamp);
  }
  bool freshCommand(ros::Time stamp, double timeout) const {
    const double age = (ros::Time::now() - stamp).toSec();
    return !stamp.isZero() && stamp > last_cmd_stamp_ && stamp >= session_start_ && age >= -skew_ &&
           age <= timeout;
  }
  void cmdPoseCb(const PoseEvent& event) {
    auto msg = event.getMessage();
    auto stamp = msg->header.stamp;
    if (!stamp.isZero() && stamp == active_goal_stamp_) return;  // 同一目标幂等
    if (!canCommand() || !freshCommand(stamp, pose_cmd_timeout_) ||
        fsm_ == State::VEL_CTRL || fsm_ == State::POSE_REF ||
        (fsm_ == State::POSE_CTRL && (owner_ != event.getPublisherName() || !reached_))) {
      rejectGoal(stamp, "busy, inactive or stale");
      return;
    }
    if (!isPoseFinite(msg->pose) || !isValidPoseFrameId(msg->header.frame_id)) {
      rejectGoal(stamp, "invalid pose or frame");
      return;
    }
    const bool force_abs_map = (msg->header.frame_id != "takeoff");
    const double gx =
        (!force_abs_map && relative_xy_) ? (takeoff_x_ + msg->pose.position.x) : msg->pose.position.x;
    const double gy =
        (!force_abs_map && relative_xy_) ? (takeoff_y_ + msg->pose.position.y) : msg->pose.position.y;
    const double gz =
        (!force_abs_map && relative_z_) ? (takeoff_z_ + msg->pose.position.z) : msg->pose.position.z;

    double gyaw = lock_takeoff_yaw_ ? takeoff_yaw_ : 0.0;
    if (!isQuatZero(msg->pose.orientation)) {
      const double raw_yaw = quatToYaw(msg->pose.orientation);
      gyaw = (!force_abs_map && relative_yaw_) ? wrapAngle(takeoff_yaw_ + raw_yaw) : raw_yaw;
    }

    if (!geofence_.contains(gx, gy, gz)) {
      rejectGoal(msg->header.stamp, "outside geofence");
      return;
    }

    goal_x_ = gx;
    goal_y_ = gy;
    goal_z_ = gz;
    goal_yaw_ = gyaw;

    last_cmd_stamp_ = active_goal_stamp_ = stamp;
    owner_ = event.getPublisherName();
    last_heartbeat_ = ros::SteadyTime::now();
    arrived_confirmed_ = arrived_timing_ = reached_ = false;
    transition(State::POSE_CTRL);
    receipt(accepted_pub_, stamp);
    ROS_INFO("[uav_ctrl] Accepted cmd_pose -> goal=(%.2f, %.2f, %.2f)", gx, gy, gz);
  }
  // Streaming map positions are distinct from acknowledged, discrete cmd_pose goals.
  // A zero quaternion on this topic only releases heading control (zero yaw rate).
  double referenceTTL() const { return std::min(0.30, pose_timeout_); }

  void poseRefCb(const PoseEvent& event) {
    const auto& msg = *event.getMessage();
    const auto& p = msg.pose.position;
    const auto& q = msg.pose.orientation;
    const auto& cur = cur_pose_.pose.position;
    const bool free_yaw = q.x == 0 && q.y == 0 && q.z == 0 && q.w == 0;
    const bool yaw_only = q.x == 0 && q.y == 0 && std::abs(q.z*q.z + q.w*q.w - 1.) < 1e-3;
    const bool owns_stream = fsm_ == State::POSE_REF && event.getPublisherName() == owner_ &&
                             ref_.remaining(referenceTTL()) > 0;
    if (!canCommand() || (fsm_ != State::HOVER && !owns_stream) || msg.header.frame_id != "map" ||
        !freshCommand(msg.header.stamp, referenceTTL()) || !isPoseFinite(msg.pose) ||
        (!free_yaw && !yaw_only) || !geofence_.contains(p.x, p.y, p.z) ||
        std::hypot(std::hypot(p.x - cur.x, p.y - cur.y), p.z - cur.z) > max_carrot_dist_ ||
        !ref_.accept(msg.header.stamp, referenceTTL(), skew_)) {
      ROS_WARN_THROTTLE(1, "[uav_ctrl] Rejected position reference: authority, time, frame or bounds");
      return;
    }
    if (fsm_ == State::HOVER) lockCurrentAsHover();
    owner_ = event.getPublisherName();
    last_cmd_stamp_ = msg.header.stamp;
    goal_x_ = p.x;
    goal_y_ = p.y;
    goal_z_ = p.z;
    ref_yaw_ = !free_yaw;
    if (ref_yaw_) goal_yaw_ = quatToYaw(q);
    transition(State::POSE_REF);
  }

  static constexpr double extendedTTL() { return 1.3; }
  using Extended = mavros_msgs::ExtendedState;

  void extendedCb(const Extended::ConstPtr& msg) {
    if (!extended_.accept(msg->header.stamp, extendedTTL(), skew_)) return;
    landed_state_ = msg->landed_state;
    if (fsm_ != State::TOUCHDOWN) return;
    const bool ground = landed_state_ == Extended::LANDED_STATE_ON_GROUND;
    if (!ground) worker_.permit(Task::NONE);
    touchdown_gate_.observe((msg->header.stamp - touchdown_start_).toSec(), ground);
  }

  double touchdownErrorXY() const {
    const auto& p = cur_pose_.pose.position;
    return std::hypot(p.x - goal_x_, p.y - goal_y_);
  }

  bool touchdownFresh() const {
    return touchdown_ref_.remaining(referenceTTL()) > 0 && extended_.remaining(extendedTTL()) > 0 &&
           speed_.remaining(referenceTTL()) > 0 && pose_.remaining(referenceTTL()) > 0 &&
           !degraded_ && localizationTime() > 0 && withinFence();
  }

  bool levelForTouchdown() const {
    const auto& q = cur_pose_.pose.orientation;
    const double norm = q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w;
    return norm > .94 && norm < 1.07 && 2.*(q.x*q.x + q.y*q.y) <= (1.-std::cos(degToRad(15.)))*norm;
  }

  bool nearRest() const {
    return levelForTouchdown() && touchdownErrorXY() <= .15 &&
           std::abs(cur_pose_.pose.position.z-touchdown_z_) <= .12;
  }

  // The same owner must continuously confirm one immutable map landing point.
  // Its Z is the expected *resting airframe* Z, not the elevation of the pad.
  void touchdownCb(const PoseEvent& event) {
    const auto& msg = *event.getMessage();
    const auto& p = msg.pose.position;
    const auto& q = msg.pose.orientation;
    const bool entering = fsm_ == State::POSE_REF;
    const double height = cur_pose_.pose.position.z - p.z;
    if ((!entering && fsm_ != State::TOUCHDOWN) || event.getPublisherName() != owner_ ||
        !ownsControl() || !geofence_.enable || degraded_ || localizationTime() <= 0 || !withinFence() ||
        ref_yaw_ || msg.header.frame_id != "map" || !freshCommand(msg.header.stamp, referenceTTL()) ||
        !isPoseFinite(msg.pose) || q.x != 0 || q.y != 0 || q.z != 0 || q.w != 0 ||
        !geofence_.contains(p.x, p.y, p.z) || std::hypot(p.x-goal_x_, p.y-goal_y_) > 1e-5 ||
        (entering ? (ref_.remaining(referenceTTL()) <= 0 || extended_.remaining(extendedTTL()) <= 0 ||
                     landed_state_ != Extended::LANDED_STATE_IN_AIR || speed_.remaining(referenceTTL()) <= 0 ||
                     pose_.remaining(referenceTTL()) <= 0 || !levelForTouchdown() || actual_speed_ > .20 ||
                     touchdownErrorXY() > .15 || std::abs(cur_pose_.pose.position.z-goal_z_) > .10 ||
                     height <= .02 || height > .70)
                  : (touchdown_ref_.remaining(referenceTTL()) <= 0 || std::abs(p.z-touchdown_z_) > 1e-5)) ||
        !touchdown_ref_.accept(msg.header.stamp, referenceTTL(), skew_)) {
      ROS_WARN_THROTTLE(1, "[uav_ctrl] Rejected touchdown: owner=%s caller=%s state=%s h=%.3f xy=%.3f "
                        "speed=%.3f landed_state=%u, check frame and stream freshness",
                        owner_.c_str(), event.getPublisherName().c_str(), stateName(fsm_), height,
                        touchdownErrorXY(), actual_speed_, unsigned(landed_state_));
      return;
    }
    last_cmd_stamp_ = msg.header.stamp;
    if (!entering) return;
    touchdown_z_ = p.z;
    touchdown_start_ = ros::Time::now();
    touchdown_wall_ = ros::SteadyTime::now();
    touchdown_gate_.reset();
    touchdown_vz_ = 0.;
    disarm_requested_ = false;
    transition(State::TOUCHDOWN);
    ROS_INFO("[uav_ctrl] OFFBOARD descent XY=(%.3f, %.3f) rest Z=%.3f speed %.2f m/s",
             goal_x_, goal_y_, touchdown_z_, touchdown_speed_);
  }

  void stepTouchdown(double dt) {
    const double elapsed = (ros::Time::now() - touchdown_start_).toSec();
    const double height = cur_pose_.pose.position.z - touchdown_z_;
    const double xy = touchdownErrorXY();
    if (!touchdownFresh() || !levelForTouchdown() || xy > .18 || height < -.12 ||
        height > .80 || elapsed > 18. || (ros::SteadyTime::now()-touchdown_wall_).toSec() > 25. ||
        (landed_state_ != Extended::LANDED_STATE_IN_AIR &&
         landed_state_ != Extended::LANDED_STATE_LANDING &&
         landed_state_ != Extended::LANDED_STATE_ON_GROUND)) {
      ROS_ERROR("[uav_ctrl] OFFBOARD descent stopped, pilot check required: h=%.3f xy=%.3f speed=%.3f "
                "landed_state=%u time=%.2f lease=%.3f", height, xy, actual_speed_, unsigned(landed_state_),
                elapsed, touchdown_ref_.remaining(referenceTTL()));
      hover();
      transition(State::PAUSED);
      hold();
      return;
    }
    // PX4 checks for demanded descent even when the landing gear has stopped moving.
    // Only increase that demand after a sustained near-ground stop. Never infer landing from it.
    const bool stopped = elapsed >= .6 && touchdown_gate_.stoppedVertically();
    const double speed = stopped ? touchdown_contact_speed_ : touchdown_speed_;
    touchdown_vz_ = clampVal(speed, touchdown_vz_ - .6*dt, touchdown_vz_ + .6*dt);
    publishPosVelYaw(goal_x_, goal_y_, 0., 0., 0., -touchdown_vz_, 0., false, true);

    const bool allow = touchdown_gate_.canDisarm() && landed_state_ == Extended::LANDED_STATE_ON_GROUND &&
                       speed_.stamp > touchdown_start_ && pose_.stamp > touchdown_start_;
    if (!allow) {
      worker_.permit(Task::NONE);
    } else {
      worker_.permit(Task::DISARM, std::min({.12, state_.remaining(state_timeout_),
          extended_.remaining(extendedTTL()), touchdown_ref_.remaining(referenceTTL()),
          pose_.remaining(referenceTTL()), speed_.remaining(referenceTTL()), localizationTime()}));
      if (!disarm_requested_ && worker_.request(Task::DISARM)) {
        disarm_requested_ = true;
        ROS_INFO("[uav_ctrl] Ground confirmed. Requesting normal disarm once, h=%.3f speed=%.3f", height, actual_speed_);
      }
    }
    ROS_INFO_THROTTLE(1., "[uav_ctrl] TOUCHDOWN h=%.3f xy=%.3f vz_cmd=%.3f speed=%.3f landed_state=%u",
                      height, xy, -touchdown_vz_, actual_speed_, unsigned(landed_state_));
  }

  void cmdVelCb(const VelEvent& event) {
    auto msg = event.getMessage();
    if (!canCommand() || fsm_ == State::POSE_CTRL || fsm_ == State::POSE_REF ||
        (fsm_ == State::VEL_CTRL && owner_ != event.getPublisherName()) || !isTwistFinite(msg->twist) ||
        !isValidVelFrameId(msg->header.frame_id) || !freshCommand(msg->header.stamp, vel_cmd_timeout_)) {
      ROS_WARN_THROTTLE(2, "[uav_ctrl] Rejected velocity: inactive, busy, invalid or stale");
      return;
    }
    owner_ = event.getPublisherName();
    last_cmd_stamp_ = msg->header.stamp;
    vel_body_frame_ = msg->header.frame_id == "base_link" || msg->header.frame_id == "body";
    auto limited = limitHorizontal(msg->twist.linear.x, msg->twist.linear.y, max_vel_cmd_xy_);
    vel_vx_ = limited.first;
    vel_vy_ = limited.second;
    vel_vz_ = clampVal(msg->twist.linear.z, -max_vel_cmd_z_, max_vel_cmd_z_);
    vel_yaw_rate_ = clampVal(msg->twist.angular.z, -max_yaw_rate_, max_yaw_rate_);
    vel_cmd_.accept(msg->header.stamp, vel_cmd_timeout_, skew_);
    transition(State::VEL_CTRL);
  }

  void beginLanding() {
    cancelGoal();
    landing_hold_valid_ = isMavrosPoseFresh();
    lockCurrentAsHover();
    seen_auto_land_ = false;
    land_attempts_ = 0;
    land_start_ = ros::SteadyTime::now();
    transition(State::LANDING);
  }
  bool onLandSrv(ros::ServiceEvent<std_srvs::Trigger::Request, std_srvs::Trigger::Response>& event) {
    auto& res = event.getResponse();
    if (fsm_ == State::TOUCHDOWN || (!owner_.empty() && event.getCallerName() != owner_) ||
        fsm_ == State::PAUSED || !connected() ||
        !fcu_state_.armed || (!ownsControl() && !(landing() && fcu_state_.mode == "AUTO.LAND")) ||
        (!active() && !landing())) {
      res.success = false;
      res.message = "No active flight authority.";
    } else {
      if (fsm_ != State::LANDING) beginLanding();
      res.success = true;
      res.message = "Landing scheduled. Verify terminal state.";
    }
    return true;
  }
  bool onHoverSrv(std_srvs::Trigger::Request&, std_srvs::Trigger::Response& res) {
    res.success = canCommand();
    if (res.success) {
      hover();
      transition(State::PAUSED);
      session_start_ = ros::Time::now();
    }
    res.message = res.success ? "Holding position. Goal cancelled." : "No active flight authority.";
    return true;
  }

  bool onResumeSrv(std_srvs::Trigger::Request&, std_srvs::Trigger::Response& res) {
    res.success = !degraded_ && fsm_ == State::PAUSED && ownsControl() && localizationTime() > 0 && withinFence();
    if (res.success) {
      session_start_ = ros::Time::now();
      hover();
    }
    res.message = res.success ? "Ready for a new goal." : "Not paused or unavailable.";
    return true;
  }

  void publishPosVelYaw(double x, double y, double z, double vx, double vy, double vz, double yaw_rad,
                        bool use_yaw = true, bool vertical_velocity_only = false) {
    mavros_msgs::PositionTarget msg;
    msg.header.stamp = ros::Time::now();
    msg.header.frame_id = "map";
    msg.coordinate_frame = mavros_msgs::PositionTarget::FRAME_LOCAL_NED;
    msg.type_mask = mavros_msgs::PositionTarget::IGNORE_AFX | mavros_msgs::PositionTarget::IGNORE_AFY |
                    mavros_msgs::PositionTarget::IGNORE_AFZ |
                    (use_yaw ? mavros_msgs::PositionTarget::IGNORE_YAW_RATE
                             : mavros_msgs::PositionTarget::IGNORE_YAW);
    if (vertical_velocity_only) msg.type_mask |= mavros_msgs::PositionTarget::IGNORE_PZ;
    msg.position.x = x;
    msg.position.y = y;
    msg.position.z = z;
    msg.velocity.x = vx;
    msg.velocity.y = vy;
    msg.velocity.z = vz;
    msg.yaw = use_yaw ? yaw_rad : 0.0;
    msg.yaw_rate = 0.0;
    setpoint_pub_.publish(msg);
  }

  void publishVelYawRate(double vx, double vy, double vz, double yaw_rate, bool body_frame) {
    mavros_msgs::PositionTarget msg;
    msg.header.stamp = ros::Time::now();
    msg.header.frame_id = body_frame ? "base_link" : "map";
    msg.coordinate_frame = body_frame ? mavros_msgs::PositionTarget::FRAME_BODY_NED
                                      : mavros_msgs::PositionTarget::FRAME_LOCAL_NED;
    msg.type_mask = mavros_msgs::PositionTarget::IGNORE_PX | mavros_msgs::PositionTarget::IGNORE_PY |
                    mavros_msgs::PositionTarget::IGNORE_PZ | mavros_msgs::PositionTarget::IGNORE_AFX |
                    mavros_msgs::PositionTarget::IGNORE_AFY | mavros_msgs::PositionTarget::IGNORE_AFZ |
                    mavros_msgs::PositionTarget::IGNORE_YAW;
    msg.velocity.x = vx;
    msg.velocity.y = vy;
    msg.velocity.z = vz;
    msg.yaw_rate = yaw_rate;
    setpoint_pub_.publish(msg);
  }

  void publishStatus() {
    std_msgs::Bool b;
    b.data = canCommand();
    ready_pub_.publish(b);
    b.data = fsm_ == State::POSE_CTRL && arrived_confirmed_;
    arrived_pub_.publish(b);
    if (fsm_ == State::POSE_CTRL) {
      receipt(accepted_pub_, active_goal_stamp_);
      if (reached_) receipt(reached_stamp_pub_, active_goal_stamp_);
    }
    receipt(cancelled_pub_, cancelled_stamp_);
    receipt(rejected_stamp_pub_, last_rejected_stamp_);
    std_msgs::String status;
    status.data = localizationStatus();
    localization_pub_.publish(status);
    status.data = stateName(fsm_);
    state_pub_.publish(status);
  }

  void hold() {
    if (isMavrosPoseFresh()) publishPosVelYaw(cmd_x_, cmd_y_, cmd_z_, 0, 0, 0, cmd_yaw_);
  }
  void checkAuthority() {
    if (!connected()) {
      ROS_ERROR("[uav_ctrl] FCU state missing. Revoking session.");
      finish(State::LINK_LOST);
    } else if (!fcu_state_.armed) {
      const bool touchdown = fsm_ == State::TOUCHDOWN && touchdownFresh() &&
                             touchdown_gate_.observedLanding() && landed_state_ == Extended::LANDED_STATE_ON_GROUND &&
                             nearRest() && actual_speed_ <= .10;
      finish((landing() && seen_auto_land_) || touchdown ? State::LANDED : State::DISARMED);
    } else if (landing() && fcu_state_.mode == "AUTO.LAND") {
      seen_auto_land_ = true;
      worker_.permit(Task::NONE);
    } else if (fcu_state_.mode != "OFFBOARD" || (landing() && seen_auto_land_)) {
      ROS_WARN("[uav_ctrl] Yielding to pilot/FCU, mode=%s", fcu_state_.mode.c_str());
      finish(State::RELEASED);
    }
  }

  void stepWaiting() {
    if (!connected() || degraded_ || localizationTime() <= 0 || !withinFence()) {
      worker_.permit(Task::NONE);
      transition(State::WAIT_FCU);
      ROS_WARN_THROTTLE(3, "[uav_ctrl] Waiting for fresh FCU, localization and valid fence");
      return;
    }
    if (fsm_ == State::WAIT_FCU) {
      if (if_modify_vel_param_ && !configured_) {
        configured_ = true;
        if (fcu_state_.armed || fcu_state_.mode == "OFFBOARD") {
          ROS_WARN("[uav_ctrl] Refusing parameter writes when armed or OFFBOARD");
        } else {
          setPx4FloatParam("MPC_XY_VEL_MAX", max_vel_xy_);
          setPx4FloatParam("MPC_Z_VEL_MAX_UP", max_vel_z_);
          setPx4FloatParam("MPC_Z_VEL_MAX_DN", max_vel_z_);
          return;  // 同步写入后，先处理积压的状态，再预热
        }
      }
      pre_start_ = ros::Time::now();
      transition(State::PRE_OFFBOARD);
    }
    lockCurrentAsHover();
    hold();
    const auto now = ros::Time::now();
    if (fsm_ == State::PRE_OFFBOARD) {
      if ((now - pre_start_).toSec() < 1.1) return;
      transition(State::WAIT_OFFBOARD);
    }
    if (ownsControl()) {
      takeoff_x_ = cmd_x_;
      takeoff_y_ = cmd_y_;
      takeoff_z_ = cmd_z_;
      takeoff_yaw_ = cmd_yaw_;
      session_start_ = now;
      transition(State::HOVER);
      return;
    }
    if (!auto_start_) return;
    const auto task = fcu_state_.mode == "OFFBOARD" ? Task::ARM : Task::OFFBOARD;
    worker_.permit(task, std::min(localizationTime(), state_.remaining(state_timeout_)));
    if ((last_req_time_.isZero() || (now - last_req_time_).toSec() > 2.0) && worker_.request(task))
      last_req_time_ = now;
  }

  void stepLanding() {
    if (seen_auto_land_) return;
    if (!landing_hold_valid_ && isMavrosPoseFresh()) {
      lockCurrentAsHover();
      landing_hold_valid_ = true;
    }
    if (landing_hold_valid_) hold();
    if (fsm_ == State::LAND_FAILED) return;
    const auto now = ros::SteadyTime::now();
    worker_.permit(Task::LAND, state_.remaining(state_timeout_));
    if ((now - land_start_).toSec() > 10 ||
        (land_attempts_ >= 4 && (now - last_land_request_).toSec() > 1.5)) {
      ROS_ERROR("[uav_ctrl] Land unconfirmed. Pilot takeover required.");
      transition(State::LAND_FAILED);
      return;
    }
    if ((!land_attempts_ || (now - last_land_request_).toSec() > 1.5) && worker_.request(Task::LAND)) {
      ++land_attempts_;
      last_land_request_ = now;
      ROS_INFO("[uav_ctrl] Landing request %d/4", land_attempts_);
    }
  }

  void stepReference(double dt) {
    if (ref_.remaining(referenceTTL()) <= 0 || degraded_) {
      ROS_WARN("[uav_ctrl] Position reference expired or degraded. Holding current position.");
      hover();
      hold();
      return;
    }
    const auto& p = cur_pose_.pose.position;
    // The caller already generates the trajectory. Bound reference movement
    // independently here and never forward raw velocity or acceleration inputs.
    const auto res = stepCarrotPosition(p.x, p.y, p.z, cmd_x_, cmd_y_, cmd_z_,
                                        goal_x_, goal_y_, goal_z_, cruise_speed_xy_,
                                        cruise_speed_z_, max_carrot_dist_, dt);
    cmd_x_ = res.cmd_x;
    cmd_y_ = res.cmd_y;
    cmd_z_ = res.cmd_z;
    cmd_yaw_ = ref_yaw_ ? stepYawSmooth(cmd_yaw_, goal_yaw_, max_yaw_rate_, dt)
                        : quatToYaw(cur_pose_.pose.orientation);
    publishPosVelYaw(cmd_x_, cmd_y_, cmd_z_, 0, 0, 0, cmd_yaw_, ref_yaw_);
  }

  void stepPosition(double dt) {
    if (heartbeat_timeout_ > 0 && (ros::SteadyTime::now() - last_heartbeat_).toSec() > heartbeat_timeout_) {
      ROS_WARN("[uav_ctrl] Goal owner heartbeat lost. Cancelling.");
      hover();
      hold();
      return;
    }
    const auto& p = cur_pose_.pose.position;
    double scale = brakingScale(cmd_x_ - goal_x_, cmd_y_ - goal_y_, cmd_z_ - goal_z_, braking_distance_);
    const auto res =
        stepCarrotPosition(p.x, p.y, p.z, cmd_x_, cmd_y_, cmd_z_, goal_x_, goal_y_, goal_z_,
                           cruise_speed_xy_ * scale, cruise_speed_z_ * scale, max_carrot_dist_, dt);
    cmd_x_ = res.cmd_x;
    cmd_y_ = res.cmd_y;
    cmd_z_ = res.cmd_z;
    cmd_yaw_ = stepYawSmooth(cmd_yaw_, goal_yaw_, max_yaw_rate_, dt);
    publishPosVelYaw(cmd_x_, cmd_y_, cmd_z_, res.vx_ff * ff_scale_, res.vy_ff * ff_scale_,
                     res.vz_ff * ff_scale_, cmd_yaw_);
    const double dist = std::hypot(std::hypot(goal_x_ - p.x, goal_y_ - p.y), goal_z_ - p.z);
    const double yaw_err = std::fabs(wrapAngle(goal_yaw_ - quatToYaw(cur_pose_.pose.orientation)));
    const bool settled = dist < threshold_distance_ && yaw_err < yaw_threshold_ &&
                         speed_.remaining(pose_timeout_) > 0 && actual_speed_ < settle_speed_;
    if (!settled) {
      arrived_timing_ = arrived_confirmed_ = false;
      return;
    }
    const auto now = ros::Time::now();
    if (!arrived_timing_) {
      arrive_start_time_ = now;
      arrived_timing_ = true;
    }
    arrived_confirmed_ = (now - arrive_start_time_).toSec() >= hold_time_;
    if (arrived_confirmed_ && !reached_) {
      reached_ = true;
      ROS_INFO("[uav_ctrl] Arrived at goal (pos_err=%.3f m, speed=%.3f m/s)", dist, actual_speed_);
    }
  }
  void step(double dt) {
    if (waiting()) {
      stepWaiting();
      return;
    }
    if (active() || landing()) checkAuthority();
    if (active() && (localizationTime() <= 0 || !withinFence())) {
      ROS_ERROR("[uav_ctrl] Localization timeout or outside fence. Requesting landing.");
      beginLanding();
    }
    if (landing()) {
      stepLanding();
    } else if (fsm_ == State::TOUCHDOWN) {
      stepTouchdown(dt);
    } else if (fsm_ == State::POSE_CTRL) {
      stepPosition(dt);
    } else if (fsm_ == State::POSE_REF) {
      stepReference(dt);
    } else if (fsm_ == State::VEL_CTRL && vel_cmd_.remaining(vel_cmd_timeout_) > 0) {
      publishVelYawRate(vel_vx_, vel_vy_, vel_vz_, vel_yaw_rate_, vel_body_frame_);
    } else if (active()) {
      if (fsm_ == State::VEL_CTRL) hover();
      hold();
    }
  }
  ros::NodeHandle nh_;
  ros::NodeHandle pnh_;

  ros::Subscriber state_sub_;
  ros::Subscriber pose_sub_;
  ros::Subscriber ext_odom_sub_, forwarded_sub_;
  ros::Publisher setpoint_pub_;
  ros::ServiceClient param_srv_;

  ros::Subscriber cmd_pose_sub_, ref_sub_, touchdown_sub_, extended_sub_;
  ros::Subscriber cmd_vel_sub_;
  ros::ServiceServer land_srv_server_;
  ros::ServiceServer hover_srv_server_, resume_srv_server_;
  ros::Publisher ready_pub_, localization_pub_;
  ros::Publisher arrived_pub_;
  ros::Publisher reached_stamp_pub_;
  ros::Publisher rejected_stamp_pub_;
  ros::Publisher state_pub_;

  ros::Subscriber velocity_sub_, heartbeat_sub_;
  ros::Publisher accepted_pub_, cancelled_pub_;
  // Parameters
  bool if_physical_ = true;
  double control_rate_ = 20.0;
  double cruise_speed_xy_ = 0.6;
  double cruise_speed_z_ = 0.35;
  double max_yaw_rate_ = degToRad(30.0);
  double yaw_threshold_ = degToRad(8.0);
  double max_vel_cmd_xy_ = 0.8;
  double max_vel_cmd_z_ = 0.4;
  double vel_cmd_timeout_ = 0.5;
  double max_carrot_dist_ = 0.6;
  double threshold_distance_ = 0.2;
  double hold_time_ = 1.0;
  bool relative_xy_ = true;
  bool relative_z_ = false;
  bool relative_yaw_ = false;
  bool lock_takeoff_yaw_ = true;
  double pose_timeout_ = 0.5;
  std::string ext_odom_topic_, bridge_odom_topic_;
  double ext_odom_timeout_ = 0.5;
  bool ext_odom_enabled_ = false;
  Geofence geofence_;
  bool if_modify_vel_param_ = false;
  double max_vel_xy_ = 0.8, max_vel_z_ = 0.5;

  bool auto_start_ = false, configured_ = false;
  double state_timeout_, skew_, pose_cmd_timeout_, heartbeat_timeout_, settle_speed_, ff_scale_,
      braking_distance_;
  State fsm_ = State::WAIT_FCU;
  struct PendingOdom {
    bool source, poor;
    ros::SteadyTime receipt;
  };
  std::map<ros::Time, PendingOdom> unmatched_;
  Sample paired_, healthy_;
  bool degraded_ = false;
  double max_variance_ = 0.1;
  ros::Publisher bridge_delay_pub_;
  Sample state_, pose_, odom_, forwarded_, speed_, vel_cmd_, ref_;
  Sample extended_, touchdown_ref_;
  uav_ctrl::TouchdownGate touchdown_gate_;
  ros::Time touchdown_start_;
  ros::SteadyTime touchdown_wall_;
  uint8_t landed_state_ = Extended::LANDED_STATE_UNDEFINED;
  double touchdown_speed_ = .14, touchdown_contact_speed_ = .30, touchdown_vz_ = 0., touchdown_z_ = 0.;
  bool disarm_requested_ = false;
  bool ref_yaw_ = true;
  mavros_msgs::State fcu_state_;
  geometry_msgs::PoseStamped cur_pose_;
  double actual_speed_ = 0;
  std::string owner_;
  ros::Time pre_start_, last_req_time_, session_start_, last_cmd_stamp_;
  ros::SteadyTime last_heartbeat_, land_start_, last_land_request_;
  double takeoff_x_ = 0.0, takeoff_y_ = 0.0, takeoff_z_ = 0.0, takeoff_yaw_ = 0.0;
  double cmd_x_ = 0.0, cmd_y_ = 0.0, cmd_z_ = 0.0, cmd_yaw_ = 0.0;
  double goal_x_ = 0.0, goal_y_ = 0.0, goal_z_ = 0.0, goal_yaw_ = 0.0;

  bool vel_body_frame_ = false;
  double vel_vx_ = 0.0, vel_vy_ = 0.0, vel_vz_ = 0.0, vel_yaw_rate_ = 0.0;

  bool arrived_timing_ = false;
  bool arrived_confirmed_ = false;
  ros::Time arrive_start_time_;
  ros::Time active_goal_stamp_;

  ros::Time last_rejected_stamp_, cancelled_stamp_;
  bool landing_hold_valid_ = false;
  bool reached_ = false, seen_auto_land_ = false;
  int land_attempts_ = 0;
  Worker worker_;
};
}  // namespace

int main(int argc, char** argv) {
  ros::init(argc, argv, "uav_ctrl_node");
  ros::NodeHandle nh, pnh("~");
  try {
    UavBaseController ctrl(nh, pnh);
    ctrl.spin();
  } catch (const std::exception& err) {
    ROS_FATAL("[uav_ctrl] %s", err.what());
    return 1;
  }
  return 0;
}
