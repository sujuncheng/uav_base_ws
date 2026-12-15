/**
 * @file uav_ctrl_node.cpp
 * @brief 独立、可插拔的 PX4 飞控安全执行底座节点（零自定义消息）
 *
 * 定位：专门负责所有底层安全与飞控执行逻辑（写稳封版、业务层无需改动）：
 *   - MAVROS 心跳与 OFFBOARD / ARM 管理（区分仿真与实机，服务调用异步非阻塞）
 *   - 水平/垂直协同平滑插值 + Carrot 领先距离平滑线性衰减 + Yaw 最短角插值
 *   - 速度指令 (cmd_vel) 支持机体系 FLU / 世界系 ENU 白名单校验，且带超时自动刹停悬停
 *   - 双重定位看门狗（MAVROS Pose + 实机外部 SLAM /Odometry）+ 时间戳冻结检测 + NaN 过滤
 *   - 电子围栏（拒收越界指令 + 越界原地急停）与飞手优先不抢权降落
 *
 * 标准 ROS 接口（100% 内置消息，零自定义 .msg）：
 *   订阅:
 *     /uav_ctrl/cmd_pose  (geometry_msgs/PoseStamped)  目标位姿（frame_id 白名单: "", "takeoff", "map"；
 *                                                      四元数全 0 表示保持航向；需事务握手时请填唯一非零 stamp）
 *     /uav_ctrl/cmd_vel   (geometry_msgs/TwistStamped) 速度微调（frame_id 白名单: "", "map", "base_link", "body"；
 *                                                      与 cmd_pose 互斥，切入速度控制会清除上一航点到点状态）
 *   服务:
 *     /uav_ctrl/land      (std_srvs/Trigger)           触发安全降落
 *     /uav_ctrl/hover     (std_srvs/Trigger)           立刻原地刹停悬停
 *   发布:
 *     /uav_ctrl/ready          (std_msgs/Bool)         true 表示已就绪且处于 OFFBOARD，可接收上层指令
 *     /uav_ctrl/arrived        (std_msgs/Bool)         true 表示当前 cmd_pose 已稳定到达（调试/简单订阅用）
 *     /uav_ctrl/reached_stamp  (std_msgs/Time)         稳定到达目标点时回执其 cmd_pose.header.stamp（零竞态握手）
 *     /uav_ctrl/rejected_stamp (std_msgs/Time)         拒收越界/非法目标点时回执 stamp（零 stamp 时补当前时间）
 *     /uav_ctrl/state          (std_msgs/String)       当前内部 FSM 状态名
 */

#include <algorithm>
#include <atomic>
#include <cmath>
#include <condition_variable>
#include <mutex>
#include <string>
#include <thread>

#include <geometry_msgs/PoseStamped.h>
#include <geometry_msgs/TwistStamped.h>
#include <mavros_msgs/CommandBool.h>
#include <mavros_msgs/CommandTOL.h>
#include <mavros_msgs/ParamSet.h>
#include <mavros_msgs/PositionTarget.h>
#include <mavros_msgs/SetMode.h>
#include <mavros_msgs/State.h>
#include <nav_msgs/Odometry.h>
#include <ros/ros.h>
#include <std_msgs/Bool.h>
#include <std_msgs/String.h>
#include <std_msgs/Time.h>
#include <std_srvs/Trigger.h>

#include "uav_ctrl/uav_ctrl_math.hpp"

namespace {

using namespace uav_ctrl::math;

enum class CtrlState {
  WAIT_FCU,
  PRE_OFFBOARD,
  WAIT_OFFBOARD,
  HOVER,
  POSE_CTRL,
  VEL_CTRL,
  LANDING,
  FAILSAFE
};

enum class MavrosSrvTask {
  NONE,
  LAND,
  SET_OFFBOARD,
  ARM
};

const char* stateName(CtrlState s) {
  switch (s) {
    case CtrlState::WAIT_FCU:      return "WAIT_FCU";
    case CtrlState::PRE_OFFBOARD:  return "PRE_OFFBOARD";
    case CtrlState::WAIT_OFFBOARD: return "WAIT_OFFBOARD";
    case CtrlState::HOVER:         return "HOVER";
    case CtrlState::POSE_CTRL:     return "POSE_CTRL";
    case CtrlState::VEL_CTRL:      return "VEL_CTRL";
    case CtrlState::LANDING:       return "LANDING";
    case CtrlState::FAILSAFE:      return "FAILSAFE";
  }
  return "UNKNOWN";
}

class UavBaseController {
 public:
  UavBaseController(ros::NodeHandle& nh, ros::NodeHandle& pnh) : nh_(nh), pnh_(pnh) {
    loadParams();

    // MAVROS 底层接口
    state_sub_ = nh_.subscribe<mavros_msgs::State>("/mavros/state", 10, &UavBaseController::stateCb, this);
    pose_sub_ = nh_.subscribe<geometry_msgs::PoseStamped>("/mavros/local_position/pose", 10, &UavBaseController::poseCb, this);
    if (ext_odom_enabled_) {
      ext_odom_sub_ = nh_.subscribe<nav_msgs::Odometry>(ext_odom_topic_, 10, &UavBaseController::extOdomCb, this);
      ROS_INFO("[uav_ctrl] External SLAM watchdog ENABLED on %s (timeout=%.2f s)",
               ext_odom_topic_.c_str(), ext_odom_timeout_);
    }
    setpoint_pub_ = nh_.advertise<mavros_msgs::PositionTarget>("/mavros/setpoint_raw/local", 10);

    arming_srv_ = nh_.serviceClient<mavros_msgs::CommandBool>("/mavros/cmd/arming");
    set_mode_srv_ = nh_.serviceClient<mavros_msgs::SetMode>("/mavros/set_mode");
    land_srv_ = nh_.serviceClient<mavros_msgs::CommandTOL>("/mavros/cmd/land");
    param_srv_ = nh_.serviceClient<mavros_msgs::ParamSet>("/mavros/param/set");

    // 面向业务层的标准 ROS 接口（零自定义 msg）
    cmd_pose_sub_ = nh_.subscribe<geometry_msgs::PoseStamped>("/uav_ctrl/cmd_pose", 10, &UavBaseController::cmdPoseCb, this);
    cmd_vel_sub_  = nh_.subscribe<geometry_msgs::TwistStamped>("/uav_ctrl/cmd_vel", 10, &UavBaseController::cmdVelCb, this);
    land_srv_server_  = nh_.advertiseService("/uav_ctrl/land", &UavBaseController::onLandSrv, this);
    hover_srv_server_ = nh_.advertiseService("/uav_ctrl/hover", &UavBaseController::onHoverSrv, this);

    ready_pub_          = nh_.advertise<std_msgs::Bool>("/uav_ctrl/ready", 10);
    arrived_pub_        = nh_.advertise<std_msgs::Bool>("/uav_ctrl/arrived", 10);
    reached_stamp_pub_  = nh_.advertise<std_msgs::Time>("/uav_ctrl/reached_stamp", 10);
    rejected_stamp_pub_ = nh_.advertise<std_msgs::Time>("/uav_ctrl/rejected_stamp", 10);
    state_pub_          = nh_.advertise<std_msgs::String>("/uav_ctrl/state", 10);

    // 启动后台异步 MAVROS 服务调用线程，确保 20Hz 控制环永不被服务阻塞
    mavros_srv_worker_ = std::thread(&UavBaseController::mavrosSrvWorkerLoop, this);
  }

  ~UavBaseController() {
    {
      std::lock_guard<std::mutex> lock(srv_mutex_);
      shutdown_worker_ = true;
    }
    srv_cv_.notify_all();
    if (mavros_srv_worker_.joinable()) {
      mavros_srv_worker_.join();
    }
  }

  void spin() {
    ros::Rate rate(control_rate_);
    const double nominal_dt = 1.0 / control_rate_;
    ros::Time last_step_time = ros::Time::now();

    while (ros::ok()) {
      ros::spinOnce();

      const ros::Time now = ros::Time::now();
      double raw_dt = (now - last_step_time).toSec();
      last_step_time = now;

      if (raw_dt > 2.5 * nominal_dt) {
        ROS_WARN_THROTTLE(1.0, "[uav_ctrl] Control loop overrun: dt=%.3f s (nominal=%.3f s)",
                          raw_dt, nominal_dt);
      }
      const double dt = (raw_dt > 0.0) ? clampVal(raw_dt, 1e-3, 0.2) : nominal_dt;

      step(dt);
      publishStatus();
      rate.sleep();
    }
  }

 private:
  void loadParams() {
    pnh_.param("if_physical", if_physical_, false);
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

    pnh_.param("max_carrot_dist", max_carrot_dist_, 0.6);
    pnh_.param("threshold_distance", threshold_distance_, 0.2);
    pnh_.param("hold_time", hold_time_, 1.0);

    pnh_.param("relative_xy", relative_xy_, true);
    pnh_.param("relative_z", relative_z_, false);
    pnh_.param("relative_yaw", relative_yaw_, false);
    pnh_.param("lock_takeoff_yaw", lock_takeoff_yaw_, true);

    pnh_.param("pose_timeout", pose_timeout_, 0.5);
    pnh_.param<std::string>("ext_odom_topic", ext_odom_topic_, "/Odometry");
    pnh_.param("ext_odom_timeout", ext_odom_timeout_, 0.5);

    pnh_.param("geofence/enable", geofence_.enable, true);
    pnh_.param("geofence/x_min", geofence_.x_min, -10.0);
    pnh_.param("geofence/x_max", geofence_.x_max,  10.0);
    pnh_.param("geofence/y_min", geofence_.y_min, -10.0);
    pnh_.param("geofence/y_max", geofence_.y_max,  10.0);
    pnh_.param("geofence/z_min", geofence_.z_min,  -0.5);
    pnh_.param("geofence/z_max", geofence_.z_max,   5.0);

    pnh_.param("if_modify_vel_param", if_modify_vel_param_, false);
    pnh_.param("max_vel_xy", max_vel_xy_, 0.8);
    pnh_.param("max_vel_z", max_vel_z_, 0.5);

    control_rate_ = std::max(5.0, control_rate_);
    cruise_speed_xy_ = std::max(0.05, cruise_speed_xy_);
    cruise_speed_z_ = std::max(0.05, cruise_speed_z_);
    max_yaw_rate_ = degToRad(std::max(1.0, max_yaw_rate_deg));
    yaw_threshold_ = degToRad(std::max(1.0, yaw_threshold_deg));
    max_vel_cmd_xy_ = std::max(0.05, max_vel_cmd_xy_);
    max_vel_cmd_z_ = std::max(0.05, max_vel_cmd_z_);
    vel_cmd_timeout_ = std::max(0.1, vel_cmd_timeout_);
    max_carrot_dist_ = std::max(0.1, max_carrot_dist_);
    threshold_distance_ = std::max(0.05, threshold_distance_);
    hold_time_ = std::max(0.0, hold_time_);
    pose_timeout_ = std::max(0.1, pose_timeout_);
    ext_odom_timeout_ = std::max(0.1, ext_odom_timeout_);

    ext_odom_enabled_ = if_physical_ && !ext_odom_topic_.empty();

    ROS_INFO("[uav_ctrl] Initialized (if_physical=%s, v_xy=%.2f, v_z=%.2f m/s, geofence=%s)",
             if_physical_ ? "true" : "false", cruise_speed_xy_, cruise_speed_z_,
             geofence_.enable ? "ON" : "OFF");
  }

  bool isActiveState() const {
    return fsm_state_ == CtrlState::HOVER ||
           fsm_state_ == CtrlState::POSE_CTRL ||
           fsm_state_ == CtrlState::VEL_CTRL;
  }

  void transitionTo(CtrlState next) {
    if (fsm_state_ != next) {
      ROS_INFO("[uav_ctrl] %s -> %s", stateName(fsm_state_), stateName(next));
      fsm_state_ = next;
    }
  }

  bool isMavrosPoseFresh() const {
    return pose_received_ && (ros::Time::now() - last_pose_time_).toSec() <= pose_timeout_;
  }

  bool isExtOdomFresh() const {
    if (!ext_odom_enabled_) return true;
    return ext_odom_received_ && (ros::Time::now() - last_ext_odom_time_).toSec() <= ext_odom_timeout_;
  }

  bool isLocalizationHealthy() const {
    return isMavrosPoseFresh() && isExtOdomFresh();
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

  // -------------------- Async MAVROS Service Worker --------------------
  void enqueueMavrosTask(MavrosSrvTask task) {
    std::lock_guard<std::mutex> lock(srv_mutex_);
    if (srv_in_flight_) {
      ROS_WARN_THROTTLE(1.0, "[uav_ctrl] Previous MAVROS service call still in flight, skipping duplicate request.");
      return;
    }
    pending_srv_task_ = task;
    srv_in_flight_ = true;
    srv_cv_.notify_one();
  }

  void mavrosSrvWorkerLoop() {
    while (true) {
      MavrosSrvTask task = MavrosSrvTask::NONE;
      {
        std::unique_lock<std::mutex> lock(srv_mutex_);
        srv_cv_.wait(lock, [this]() {
          return shutdown_worker_ || pending_srv_task_ != MavrosSrvTask::NONE;
        });
        if (shutdown_worker_) {
          break;
        }
        task = pending_srv_task_;
        pending_srv_task_ = MavrosSrvTask::NONE;
      }

      if (task == MavrosSrvTask::LAND) {
        executeLandSync();
      } else if (task == MavrosSrvTask::SET_OFFBOARD) {
        if (set_mode_srv_.waitForExistence(ros::Duration(0.5))) {
          mavros_msgs::SetMode mode_srv;
          mode_srv.request.custom_mode = "OFFBOARD";
          if (set_mode_srv_.call(mode_srv) && mode_srv.response.mode_sent) {
            ROS_INFO("[uav_ctrl] OFFBOARD mode requested.");
          }
        } else {
          ROS_WARN_THROTTLE(2.0, "[uav_ctrl] /mavros/set_mode unavailable.");
        }
      } else if (task == MavrosSrvTask::ARM) {
        if (arming_srv_.waitForExistence(ros::Duration(0.5))) {
          mavros_msgs::CommandBool arm_cmd;
          arm_cmd.request.value = true;
          if (arming_srv_.call(arm_cmd) && arm_cmd.response.success) {
            ROS_INFO("[uav_ctrl] Vehicle armed.");
          }
        } else {
          ROS_WARN_THROTTLE(2.0, "[uav_ctrl] /mavros/cmd/arming unavailable.");
        }
      }

      {
        std::lock_guard<std::mutex> lock(srv_mutex_);
        srv_in_flight_ = false;
      }
    }
  }

  void executeLandSync() {
    if (land_srv_.waitForExistence(ros::Duration(0.5))) {
      mavros_msgs::CommandTOL land_cmd;
      if (land_srv_.call(land_cmd) && land_cmd.response.success) {
        ROS_INFO("[uav_ctrl] Land command accepted by FCU.");
        return;
      }
    }
    if (set_mode_srv_.waitForExistence(ros::Duration(0.5))) {
      mavros_msgs::SetMode land_mode;
      land_mode.request.custom_mode = "AUTO.LAND";
      if (set_mode_srv_.call(land_mode) && land_mode.response.mode_sent) {
        ROS_INFO("[uav_ctrl] AUTO.LAND mode requested.");
        return;
      }
    }
    ROS_ERROR("[uav_ctrl] AUTO.LAND request was rejected or MAVROS service unavailable!");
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

  // -------------------- Callbacks --------------------
  void stateCb(const mavros_msgs::State::ConstPtr& msg) {
    fcu_state_ = *msg;
  }

  void poseCb(const geometry_msgs::PoseStamped::ConstPtr& msg) {
    if (!isPoseFinite(msg->pose)) {
      ROS_WARN_THROTTLE(1.0, "[uav_ctrl] Ignored non-finite /mavros/local_position/pose!");
      return;
    }
    const ros::Time now = ros::Time::now();
    if (!msg->header.stamp.isZero()) {
      if (now < last_pose_time_) {
        has_last_pose_stamp_ = false;  // 仿真时钟复位
      }
      if (has_last_pose_stamp_ && msg->header.stamp <= last_pose_stamp_) {
        ROS_WARN_THROTTLE(1.0, "[uav_ctrl] Frozen/non-monotonic /mavros/local_position/pose stamp, ignoring!");
        return;
      }
      last_pose_stamp_ = msg->header.stamp;
      has_last_pose_stamp_ = true;
    }
    cur_pose_ = *msg;
    last_pose_time_ = now;
    pose_received_ = true;
  }

  void extOdomCb(const nav_msgs::Odometry::ConstPtr& msg) {
    if (!isPoseFinite(msg->pose.pose)) {
      ROS_WARN_THROTTLE(1.0, "[uav_ctrl] Ignored non-finite external odometry!");
      return;
    }
    const ros::Time now = ros::Time::now();
    if (!msg->header.stamp.isZero()) {
      if (now < last_ext_odom_time_) {
        has_last_ext_odom_stamp_ = false;
      }
      if (has_last_ext_odom_stamp_ && msg->header.stamp <= last_ext_odom_stamp_) {
        ROS_WARN_THROTTLE(1.0, "[uav_ctrl] Frozen/non-monotonic external odometry stamp on %s, ignoring!",
                          ext_odom_topic_.c_str());
        return;
      }
      last_ext_odom_stamp_ = msg->header.stamp;
      has_last_ext_odom_stamp_ = true;
    }
    last_ext_odom_time_ = now;
    ext_odom_received_ = true;
  }

  void rejectGoal(const ros::Time& stamp, const char* reason) {
    ROS_ERROR("[uav_ctrl] Rejected cmd_pose: %s. Holding current position in HOVER.", reason);
    if (isActiveState()) {
      lockCurrentAsHover();
      arrived_confirmed_ = false;
      arrived_timing_ = false;
      transitionTo(CtrlState::HOVER);
    }
    last_reached_stamp_ = ros::Time(0);
    last_rejected_stamp_ = stamp.isZero() ? ros::Time::now() : stamp;
    std_msgs::Time rej_msg;
    rej_msg.data = last_rejected_stamp_;
    rejected_stamp_pub_.publish(rej_msg);
  }

  void cmdPoseCb(const geometry_msgs::PoseStamped::ConstPtr& msg) {
    if (!isPoseFinite(msg->pose)) {
      rejectGoal(msg->header.stamp, "non-finite pose");
      return;
    }
    if (!isValidPoseFrameId(msg->header.frame_id)) {
      ROS_ERROR("[uav_ctrl] Invalid cmd_pose frame_id='%s' (allowed: '', 'takeoff', 'map').",
                msg->header.frame_id.c_str());
      rejectGoal(msg->header.stamp, "invalid frame_id");
      return;
    }
    if (!isActiveState()) {
      ROS_WARN_THROTTLE(1.0, "[uav_ctrl] Ignored cmd_pose because controller is in %s (not ready).",
                        stateName(fsm_state_));
      return;
    }

    const bool force_abs_map = (msg->header.frame_id == "map");
    const double gx = (!force_abs_map && relative_xy_) ? (takeoff_x_ + msg->pose.position.x) : msg->pose.position.x;
    const double gy = (!force_abs_map && relative_xy_) ? (takeoff_y_ + msg->pose.position.y) : msg->pose.position.y;
    const double gz = (!force_abs_map && relative_z_)  ? (takeoff_z_ + msg->pose.position.z) : msg->pose.position.z;

    double gyaw = lock_takeoff_yaw_ ? takeoff_yaw_ : 0.0;
    if (!isQuatZero(msg->pose.orientation)) {
      const double raw_yaw = quatToYaw(msg->pose.orientation);
      gyaw = (!force_abs_map && relative_yaw_) ? wrapAngle(takeoff_yaw_ + raw_yaw) : raw_yaw;
    }

    if (!geofence_.contains(gx, gy, gz)) {
      rejectGoal(msg->header.stamp, "outside geofence");
      return;
    }

    // 从速度模式切回位置模式时，先把平滑起点对齐当前真机位姿
    if (fsm_state_ == CtrlState::VEL_CTRL && isMavrosPoseFresh()) {
      cmd_x_ = cur_pose_.pose.position.x;
      cmd_y_ = cur_pose_.pose.position.y;
      cmd_z_ = cur_pose_.pose.position.z;
      cmd_yaw_ = quatToYaw(cur_pose_.pose.orientation);
    }

    goal_x_ = gx;
    goal_y_ = gy;
    goal_z_ = gz;
    goal_yaw_ = gyaw;
    active_goal_stamp_ = msg->header.stamp.isZero() ? ros::Time::now() : msg->header.stamp;
    last_reached_stamp_ = ros::Time(0);
    last_rejected_stamp_ = ros::Time(0);

    arrived_confirmed_ = false;
    arrived_timing_ = false;
    std_msgs::Bool arr_msg;
    arr_msg.data = false;
    arrived_pub_.publish(arr_msg);

    ROS_INFO("[uav_ctrl] Accepted cmd_pose -> goal=(%.2f, %.2f, %.2f), yaw=%.1f deg",
             goal_x_, goal_y_, goal_z_, goal_yaw_ * 180.0 / M_PI);
    transitionTo(CtrlState::POSE_CTRL);
  }

  void cmdVelCb(const geometry_msgs::TwistStamped::ConstPtr& msg) {
    if (!isTwistFinite(msg->twist)) {
      ROS_WARN_THROTTLE(1.0, "[uav_ctrl] Rejected non-finite /uav_ctrl/cmd_vel!");
      return;
    }
    if (!isValidVelFrameId(msg->header.frame_id)) {
      ROS_ERROR_THROTTLE(1.0, "[uav_ctrl] Rejected cmd_vel with invalid frame_id='%s' (allowed: '', 'map', 'base_link', 'body').",
                         msg->header.frame_id.c_str());
      return;
    }
    if (!isActiveState()) {
      ROS_WARN_THROTTLE(1.0, "[uav_ctrl] Ignored cmd_vel because controller is in %s (not ready).",
                        stateName(fsm_state_));
      return;
    }

    vel_body_frame_ = (msg->header.frame_id == "base_link" || msg->header.frame_id == "body");
    vel_vx_ = clampVal(msg->twist.linear.x, -max_vel_cmd_xy_, max_vel_cmd_xy_);
    vel_vy_ = clampVal(msg->twist.linear.y, -max_vel_cmd_xy_, max_vel_cmd_xy_);
    vel_vz_ = clampVal(msg->twist.linear.z, -max_vel_cmd_z_,  max_vel_cmd_z_);
    vel_yaw_rate_ = clampVal(msg->twist.angular.z, -max_yaw_rate_, max_yaw_rate_);
    last_vel_cmd_time_ = ros::Time::now();

    arrived_confirmed_ = false;
    arrived_timing_ = false;
    transitionTo(CtrlState::VEL_CTRL);
  }

  bool onLandSrv(std_srvs::Trigger::Request&, std_srvs::Trigger::Response& res) {
    if (!fcu_state_.connected || !fcu_state_.armed) {
      res.success = false;
      res.message = "Vehicle not connected or already disarmed.";
      return true;
    }
    if (fsm_state_ == CtrlState::LANDING) {
      res.success = true;
      res.message = "Landing sequence already in progress.";
      return true;
    }
    ROS_INFO("[uav_ctrl] /uav_ctrl/land service called.");
    lockCurrentAsHover();
    failsafe_pose_lost_ = false;
    entered_land_mode_ = false;
    land_retry_count_ = 0;
    enqueueMavrosTask(MavrosSrvTask::LAND);
    last_req_time_ = ros::Time::now();
    transitionTo(CtrlState::LANDING);
    res.success = true;
    res.message = "Landing sequence initiated.";
    return true;
  }

  bool onHoverSrv(std_srvs::Trigger::Request&, std_srvs::Trigger::Response& res) {
    if (!isActiveState()) {
      res.success = false;
      res.message = std::string("Controller not in active state (current: ") + stateName(fsm_state_) + ")";
      return true;
    }
    lockCurrentAsHover();
    arrived_confirmed_ = false;
    arrived_timing_ = false;
    transitionTo(CtrlState::HOVER);
    res.success = true;
    res.message = "Holding current position.";
    return true;
  }

  // -------------------- MAVROS Setpoint & Status Publishers --------------------
  void publishPosVelYaw(double x, double y, double z,
                        double vx, double vy, double vz,
                        double yaw_rad) {
    mavros_msgs::PositionTarget msg;
    msg.header.stamp = ros::Time::now();
    msg.header.frame_id = "map";
    msg.coordinate_frame = mavros_msgs::PositionTarget::FRAME_LOCAL_NED;
    msg.type_mask =
        mavros_msgs::PositionTarget::IGNORE_AFX |
        mavros_msgs::PositionTarget::IGNORE_AFY |
        mavros_msgs::PositionTarget::IGNORE_AFZ |
        mavros_msgs::PositionTarget::IGNORE_YAW_RATE;
    msg.position.x = x;
    msg.position.y = y;
    msg.position.z = z;
    msg.velocity.x = vx;
    msg.velocity.y = vy;
    msg.velocity.z = vz;
    msg.yaw = yaw_rad;
    setpoint_pub_.publish(msg);
  }

  void publishVelYawRate(double vx, double vy, double vz, double yaw_rate, bool body_frame) {
    mavros_msgs::PositionTarget msg;
    msg.header.stamp = ros::Time::now();
    msg.header.frame_id = body_frame ? "base_link" : "map";
    msg.coordinate_frame = body_frame
        ? mavros_msgs::PositionTarget::FRAME_BODY_NED
        : mavros_msgs::PositionTarget::FRAME_LOCAL_NED;
    msg.type_mask =
        mavros_msgs::PositionTarget::IGNORE_PX |
        mavros_msgs::PositionTarget::IGNORE_PY |
        mavros_msgs::PositionTarget::IGNORE_PZ |
        mavros_msgs::PositionTarget::IGNORE_AFX |
        mavros_msgs::PositionTarget::IGNORE_AFY |
        mavros_msgs::PositionTarget::IGNORE_AFZ |
        mavros_msgs::PositionTarget::IGNORE_YAW;
    msg.velocity.x = vx;
    msg.velocity.y = vy;
    msg.velocity.z = vz;
    msg.yaw_rate = yaw_rate;
    setpoint_pub_.publish(msg);
  }

  void publishStatus() {
    std_msgs::Bool ready_msg;
    ready_msg.data = isActiveState();
    ready_pub_.publish(ready_msg);

    std_msgs::Bool arrived_msg;
    arrived_msg.data = (fsm_state_ == CtrlState::POSE_CTRL && arrived_confirmed_);
    arrived_pub_.publish(arrived_msg);

    if (!last_reached_stamp_.isZero()) {
      std_msgs::Time reached_msg;
      reached_msg.data = last_reached_stamp_;
      reached_stamp_pub_.publish(reached_msg);
    }
    if (!last_rejected_stamp_.isZero()) {
      std_msgs::Time rejected_msg;
      rejected_msg.data = last_rejected_stamp_;
      rejected_stamp_pub_.publish(rejected_msg);
    }

    std_msgs::String state_msg;
    state_msg.data = stateName(fsm_state_);
    state_pub_.publish(state_msg);
  }

  // -------------------- Main FSM Step --------------------
  void step(double dt) {
    // 1. 活跃飞行阶段全局安全看门狗
    if (isActiveState()) {
      const auto& p = cur_pose_.pose.position;
      if (!fcu_state_.connected) {
        failsafe_pose_lost_ = true;
        ROS_ERROR("[uav_ctrl][SAFETY] FCU connection lost mid-flight! PILOT TAKE OVER!");
        transitionTo(CtrlState::FAILSAFE);
      } else if (!isLocalizationHealthy()) {
        failsafe_pose_lost_ = true;
        ROS_ERROR("[uav_ctrl][SAFETY] Localization timeout (%s)! Triggering FAILSAFE.",
                  !isExtOdomFresh() ? ext_odom_topic_.c_str() : "/mavros/local_position/pose");
        lockCurrentAsHover();
        transitionTo(CtrlState::FAILSAFE);
      } else if (!geofence_.contains(p.x, p.y, p.z)) {
        failsafe_pose_lost_ = false;
        lockCurrentAsHover();
        ROS_ERROR("[uav_ctrl][SAFETY] Geofence violated at (%.2f, %.2f, %.2f)! Braking & FAILSAFE.",
                  p.x, p.y, p.z);
        transitionTo(CtrlState::FAILSAFE);
      } else if (fcu_state_.mode != "OFFBOARD" || !fcu_state_.armed) {
        ROS_WARN("[uav_ctrl][SAFETY] Pilot took over or disarmed (mode=%s, armed=%d). Returning to WAIT_OFFBOARD.",
                 fcu_state_.mode.c_str(), fcu_state_.armed ? 1 : 0);
        lockCurrentAsHover();
        arrived_confirmed_ = false;
        arrived_timing_ = false;
        transitionTo(CtrlState::WAIT_OFFBOARD);
      }
    }

    // 2. 状态执行
    switch (fsm_state_) {
      case CtrlState::WAIT_FCU: {
        if (!fcu_state_.connected || !isMavrosPoseFresh()) {
          ROS_INFO_THROTTLE(2.0, "[uav_ctrl] Waiting for FCU and /mavros/local_position/pose...");
          break;
        }
        if (!isExtOdomFresh()) {
          ROS_INFO_THROTTLE(2.0, "[uav_ctrl] Waiting for external SLAM odometry on %s...", ext_odom_topic_.c_str());
          break;
        }

        takeoff_x_ = cur_pose_.pose.position.x;
        takeoff_y_ = cur_pose_.pose.position.y;
        takeoff_z_ = cur_pose_.pose.position.z;
        takeoff_yaw_ = quatToYaw(cur_pose_.pose.orientation);
        lockCurrentAsHover();

        if (if_modify_vel_param_) {
          setPx4FloatParam("MPC_XY_VEL_MAX", max_vel_xy_);
          setPx4FloatParam("MPC_Z_VEL_MAX_UP", max_vel_z_);
          setPx4FloatParam("MPC_Z_VEL_MAX_DN", max_vel_z_);
        }

        ROS_INFO("[uav_ctrl] FCU & localization ready. Origin=(%.2f, %.2f, %.2f), yaw=%.1f deg.",
                 takeoff_x_, takeoff_y_, takeoff_z_, takeoff_yaw_ * 180.0 / M_PI);
        pre_offboard_count_ = 0;
        transitionTo(CtrlState::PRE_OFFBOARD);
        break;
      }

      case CtrlState::PRE_OFFBOARD: {
        publishPosVelYaw(cmd_x_, cmd_y_, cmd_z_, 0.0, 0.0, 0.0, cmd_yaw_);
        if (++pre_offboard_count_ >= static_cast<int>(control_rate_)) {
          last_req_time_ = ros::Time(0);
          transitionTo(CtrlState::WAIT_OFFBOARD);
        }
        break;
      }

      case CtrlState::WAIT_OFFBOARD: {
        if (isMavrosPoseFresh()) {
          cmd_x_ = cur_pose_.pose.position.x;
          cmd_y_ = cur_pose_.pose.position.y;
          cmd_z_ = cur_pose_.pose.position.z;
          const double cur_yaw = quatToYaw(cur_pose_.pose.orientation);
          if (!origin_locked_ && lock_takeoff_yaw_) {
            takeoff_yaw_ = cur_yaw;
          }
          cmd_yaw_ = cur_yaw;
        }
        publishPosVelYaw(cmd_x_, cmd_y_, cmd_z_, 0.0, 0.0, 0.0, cmd_yaw_);

        if (fcu_state_.mode == "OFFBOARD" && fcu_state_.armed) {
          if (!isLocalizationHealthy()) {
            ROS_ERROR("[uav_ctrl][SAFETY] Localization unhealthy when entering OFFBOARD! Triggering FAILSAFE.");
            failsafe_pose_lost_ = true;
            transitionTo(CtrlState::FAILSAFE);
            break;
          }
          if (!origin_locked_) {
            takeoff_x_ = cur_pose_.pose.position.x;
            takeoff_y_ = cur_pose_.pose.position.y;
            takeoff_z_ = cur_pose_.pose.position.z;
            takeoff_yaw_ = quatToYaw(cur_pose_.pose.orientation);
            origin_locked_ = true;
          }
          lockCurrentAsHover();
          ROS_INFO("[uav_ctrl] Armed & OFFBOARD active. Ready for upper-layer commands.");
          transitionTo(CtrlState::HOVER);
          break;
        }

        if (!if_physical_) {
          if ((ros::Time::now() - last_req_time_).toSec() > 2.0) {
            if (fcu_state_.mode != "OFFBOARD") {
              enqueueMavrosTask(MavrosSrvTask::SET_OFFBOARD);
            } else if (!fcu_state_.armed) {
              enqueueMavrosTask(MavrosSrvTask::ARM);
            }
            last_req_time_ = ros::Time::now();
          }
        } else {
          ROS_INFO_THROTTLE(2.0, "[uav_ctrl] Physical mode: waiting for pilot to ARM & switch OFFBOARD (mode=%s, armed=%d).",
                            fcu_state_.mode.c_str(), fcu_state_.armed ? 1 : 0);
        }
        break;
      }

      case CtrlState::HOVER: {
        publishPosVelYaw(cmd_x_, cmd_y_, cmd_z_, 0.0, 0.0, 0.0, cmd_yaw_);
        break;
      }

      case CtrlState::POSE_CTRL: {
        const auto& cur_p = cur_pose_.pose.position;
        const double cur_yaw = quatToYaw(cur_pose_.pose.orientation);

        // 1. 水平/垂直速度协同限速 + Carrot 领先距离平滑线性衰减
        const CarrotStepResult res = stepCarrotPosition(
            cur_p.x, cur_p.y, cur_p.z,
            cmd_x_, cmd_y_, cmd_z_,
            goal_x_, goal_y_, goal_z_,
            cruise_speed_xy_, cruise_speed_z_,
            max_carrot_dist_, dt);
        cmd_x_ = res.cmd_x;
        cmd_y_ = res.cmd_y;
        cmd_z_ = res.cmd_z;
        if (res.lead_scale <= 1e-3) {
          ROS_WARN_THROTTLE(1.0, "[uav_ctrl] Vehicle lagging behind carrot (%.2f m >= %.2f m), holding carrot.",
                            res.carrot_lead, max_carrot_dist_);
        }

        // 2. Yaw 最短角平滑插值
        cmd_yaw_ = stepYawSmooth(cmd_yaw_, goal_yaw_, max_yaw_rate_, dt);

        publishPosVelYaw(cmd_x_, cmd_y_, cmd_z_, res.vx_ff, res.vy_ff, res.vz_ff, cmd_yaw_);

        // 3. 带滞回区间的到点判定（位置 + 偏航角 + hold_time）
        const double dist_err = std::sqrt(
            (goal_x_ - cur_p.x) * (goal_x_ - cur_p.x) +
            (goal_y_ - cur_p.y) * (goal_y_ - cur_p.y) +
            (goal_z_ - cur_p.z) * (goal_z_ - cur_p.z));
        const double yaw_err = std::fabs(wrapAngle(goal_yaw_ - cur_yaw));
        const double exit_dist = threshold_distance_ * 1.5;
        const double exit_yaw  = yaw_threshold_ * 1.5;

        if (!arrived_confirmed_) {
          if (!arrived_timing_) {
            if (dist_err < threshold_distance_ && yaw_err < yaw_threshold_) {
              arrived_timing_ = true;
              arrive_start_time_ = ros::Time::now();
            }
          } else {
            if (dist_err > exit_dist || yaw_err > exit_yaw) {
              arrived_timing_ = false;
            } else if ((ros::Time::now() - arrive_start_time_).toSec() >= hold_time_) {
              arrived_confirmed_ = true;
              last_reached_stamp_ = active_goal_stamp_;
              std_msgs::Time reached_msg;
              reached_msg.data = last_reached_stamp_;
              reached_stamp_pub_.publish(reached_msg);
              ROS_INFO("[uav_ctrl] Arrived at goal (pos_err=%.2f m, yaw_err=%.1f deg).",
                       dist_err, yaw_err * 180.0 / M_PI);
            }
          }
        }
        break;
      }

      case CtrlState::VEL_CTRL: {
        // 速度指令超时自动刹停切回悬停，防止上层视觉节点卡死导致撞墙
        if ((ros::Time::now() - last_vel_cmd_time_).toSec() > vel_cmd_timeout_) {
          ROS_WARN("[uav_ctrl] cmd_vel timed out (> %.2f s). Braking to HOVER.", vel_cmd_timeout_);
          lockCurrentAsHover();
          transitionTo(CtrlState::HOVER);
          publishPosVelYaw(cmd_x_, cmd_y_, cmd_z_, 0.0, 0.0, 0.0, cmd_yaw_);
          break;
        }
        publishVelYawRate(vel_vx_, vel_vy_, vel_vz_, vel_yaw_rate_, vel_body_frame_);
        break;
      }

      case CtrlState::FAILSAFE: {
        entered_land_mode_ = false;
        land_retry_count_ = 0;
        if (failsafe_pose_lost_) {
          ROS_ERROR("====================================================================");
          ROS_ERROR("[uav_ctrl][FAILSAFE] LOCALIZATION / FCU LOST! Attempting AUTO.LAND.");
          ROS_ERROR("[uav_ctrl][FAILSAFE] In indoor no-GPS flight, PX4 may reject AUTO.LAND or drift!");
          ROS_ERROR("[uav_ctrl][FAILSAFE] PILOT MUST BE READY TO TAKE OVER MANUALLY IMMEDIATELY!");
          ROS_ERROR("====================================================================");
        }
        if (fcu_state_.mode == "OFFBOARD" && isMavrosPoseFresh()) {
          publishPosVelYaw(cmd_x_, cmd_y_, cmd_z_, 0.0, 0.0, 0.0, cmd_yaw_);
        }
        enqueueMavrosTask(MavrosSrvTask::LAND);
        last_req_time_ = ros::Time::now();
        transitionTo(CtrlState::LANDING);
        break;
      }

      case CtrlState::LANDING: {
        if (!fcu_state_.armed) {
          ROS_INFO("[uav_ctrl] Vehicle landed and disarmed safely. Resetting to WAIT_OFFBOARD.");
          origin_locked_ = false;
          entered_land_mode_ = false;
          transitionTo(CtrlState::WAIT_OFFBOARD);
          break;
        }

        if (fcu_state_.mode == "AUTO.LAND") {
          entered_land_mode_ = true;
          ROS_INFO_THROTTLE(2.0, "[uav_ctrl] Landing in AUTO.LAND... (alt=%.2f m)", cur_pose_.pose.position.z);
        } else if (entered_land_mode_) {
          // 飞手在降落途中手动接管 => 绝不抢回控制权，安全退回 WAIT_OFFBOARD 待命
          ROS_WARN("[uav_ctrl][SAFETY] Pilot switched out of AUTO.LAND (mode=%s). Yielding control!",
                   fcu_state_.mode.c_str());
          entered_land_mode_ = false;
          lockCurrentAsHover();
          transitionTo(CtrlState::WAIT_OFFBOARD);
          break;
        } else {
          if (fcu_state_.mode == "OFFBOARD" && isMavrosPoseFresh()) {
            publishPosVelYaw(cmd_x_, cmd_y_, cmd_z_, 0.0, 0.0, 0.0, cmd_yaw_);
          } else if (fcu_state_.mode != "OFFBOARD") {
            ROS_WARN("[uav_ctrl][SAFETY] FCU left OFFBOARD before AUTO.LAND (mode=%s). Yielding control!",
                     fcu_state_.mode.c_str());
            lockCurrentAsHover();
            transitionTo(CtrlState::WAIT_OFFBOARD);
            break;
          }

          if ((ros::Time::now() - last_req_time_).toSec() > 1.5) {
            if (land_retry_count_ < 3) {
              land_retry_count_++;
              ROS_WARN("[uav_ctrl] Retrying AUTO.LAND (%d/3)...", land_retry_count_);
              enqueueMavrosTask(MavrosSrvTask::LAND);
              last_req_time_ = ros::Time::now();
            } else {
              ROS_ERROR_THROTTLE(1.0, "[uav_ctrl][CRITICAL] Failed to enter AUTO.LAND after 3 attempts! PILOT TAKE OVER!");
            }
          }
        }
        break;
      }
    }
  }

  ros::NodeHandle nh_;
  ros::NodeHandle pnh_;

  ros::Subscriber state_sub_;
  ros::Subscriber pose_sub_;
  ros::Subscriber ext_odom_sub_;
  ros::Publisher setpoint_pub_;
  ros::ServiceClient arming_srv_;
  ros::ServiceClient set_mode_srv_;
  ros::ServiceClient land_srv_;
  ros::ServiceClient param_srv_;

  ros::Subscriber cmd_pose_sub_;
  ros::Subscriber cmd_vel_sub_;
  ros::ServiceServer land_srv_server_;
  ros::ServiceServer hover_srv_server_;
  ros::Publisher ready_pub_;
  ros::Publisher arrived_pub_;
  ros::Publisher reached_stamp_pub_;
  ros::Publisher rejected_stamp_pub_;
  ros::Publisher state_pub_;

  // Async MAVROS worker state
  std::thread mavros_srv_worker_;
  std::mutex srv_mutex_;
  std::condition_variable srv_cv_;
  MavrosSrvTask pending_srv_task_ = MavrosSrvTask::NONE;
  bool srv_in_flight_ = false;
  bool shutdown_worker_ = false;

  // Parameters
  bool if_physical_ = false;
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
  std::string ext_odom_topic_ = "/Odometry";
  double ext_odom_timeout_ = 0.5;
  bool ext_odom_enabled_ = false;
  Geofence geofence_;
  bool if_modify_vel_param_ = false;
  double max_vel_xy_ = 0.8, max_vel_z_ = 0.5;

  // Runtime state
  CtrlState fsm_state_ = CtrlState::WAIT_FCU;
  mavros_msgs::State fcu_state_;
  geometry_msgs::PoseStamped cur_pose_;
  bool pose_received_ = false;
  ros::Time last_pose_time_;
  bool has_last_pose_stamp_ = false;
  ros::Time last_pose_stamp_;

  bool ext_odom_received_ = false;
  ros::Time last_ext_odom_time_;
  bool has_last_ext_odom_stamp_ = false;
  ros::Time last_ext_odom_stamp_;
  ros::Time last_req_time_;

  bool origin_locked_ = false;
  double takeoff_x_ = 0.0, takeoff_y_ = 0.0, takeoff_z_ = 0.0, takeoff_yaw_ = 0.0;
  double cmd_x_ = 0.0, cmd_y_ = 0.0, cmd_z_ = 0.0, cmd_yaw_ = 0.0;
  double goal_x_ = 0.0, goal_y_ = 0.0, goal_z_ = 0.0, goal_yaw_ = 0.0;
  int pre_offboard_count_ = 0;

  bool vel_body_frame_ = false;
  double vel_vx_ = 0.0, vel_vy_ = 0.0, vel_vz_ = 0.0, vel_yaw_rate_ = 0.0;
  ros::Time last_vel_cmd_time_;

  bool arrived_timing_ = false;
  bool arrived_confirmed_ = false;
  ros::Time arrive_start_time_;
  ros::Time active_goal_stamp_;
  ros::Time last_reached_stamp_;
  ros::Time last_rejected_stamp_;

  bool failsafe_pose_lost_ = false;
  bool entered_land_mode_ = false;
  int land_retry_count_ = 0;
};

}  // namespace

int main(int argc, char** argv) {
  ros::init(argc, argv, "uav_ctrl_node");
  ros::NodeHandle nh;
  ros::NodeHandle pnh("~");

  UavBaseController ctrl(nh, pnh);
  ctrl.spin();
  return 0;
}
