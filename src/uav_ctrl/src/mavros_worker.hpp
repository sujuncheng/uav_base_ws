#pragma once

#include <mavros_msgs/CommandBool.h>
#include <mavros_msgs/CommandTOL.h>
#include <mavros_msgs/SetMode.h>
#include <ros/ros.h>

#include <condition_variable>
#include <mutex>
#include <thread>

namespace uav_ctrl {

// 只有主循环能发放许可。后台不读飞行状态，也不带锁等待 RPC。
// 撤销不能撤回已发出的 RPC，但会阻止排队请求及降落回退。
class MavrosWorker {
 public:
  enum class Task { NONE, OFFBOARD, ARM, DISARM, LAND };
  explicit MavrosWorker(ros::NodeHandle& nh)
      : arm_(nh.serviceClient<mavros_msgs::CommandBool>("/mavros/cmd/arming")),
        mode_(nh.serviceClient<mavros_msgs::SetMode>("/mavros/set_mode")),
        land_(nh.serviceClient<mavros_msgs::CommandTOL>("/mavros/cmd/land")),
        thread_(&MavrosWorker::run, this) {}

  ~MavrosWorker() {
    {
      std::lock_guard<std::mutex> lock(mu_);
      stop_ = true;
    }
    cv_.notify_one();
    thread_.join();
  }

  void permit(Task task, double remaining = 0) {
    std::lock_guard<std::mutex> lock(mu_);
    if (task != allowed_) {
      allowed_ = task;
      ++generation_;
      pending_ = false;
    }
    until_ = ros::SteadyTime::now() + ros::WallDuration(std::max(0.0, remaining));
    ros_until_ = ros::Time::now() + ros::Duration(std::max(0.0, remaining));
  }

  bool request(Task task) {
    std::lock_guard<std::mutex> lock(mu_);
    if (task == Task::NONE || allowed_ != task || pending_ || busy_) return false;
    pending_ = true;
    cv_.notify_one();
    return true;
  }

 private:
  bool valid(uint64_t generation) {
    std::lock_guard<std::mutex> lock(mu_);
    return !stop_ && ros::ok() && generation == generation_ && ros::SteadyTime::now() < until_ &&
           ros::Time::now() < ros_until_;
  }

  void execute(Task task, uint64_t generation) {
    const ros::Duration timeout(0.4);
    if (!valid(generation)) return;
    if (task == Task::DISARM) {
      // Normal MAV_CMD_COMPONENT_ARM_DISARM only. Never retry an ambiguous RPC.
      mavros_msgs::CommandBool srv;
      srv.request.value = false;
      if (!arm_.waitForExistence(timeout) || !valid(generation)) {
        ROS_WARN("[uav_ctrl] Disarm authorization expired or MAVROS unavailable");
        return;
      }
      if (!arm_.call(srv) || !srv.response.success)
        ROS_ERROR("[uav_ctrl] Normal disarm rejected or unconfirmed. Check FCU; no forced disarm.");
      else
        ROS_INFO("[uav_ctrl] Disarm accepted, waiting for FCU armed=false.");
      return;
    }
    if (task == Task::ARM) {
      mavros_msgs::CommandBool srv;
      srv.request.value = true;
      if (arm_.waitForExistence(timeout) && valid(generation) && arm_.call(srv) && srv.response.success)
        ROS_INFO("[uav_ctrl] Simulation arming request accepted.");
      return;
    }
    if (task == Task::LAND) {
      mavros_msgs::CommandTOL srv;
      if (land_.waitForExistence(timeout) && valid(generation) && land_.call(srv) && srv.response.success) {
        ROS_INFO("[uav_ctrl] Land request accepted, waiting for FCU confirmation.");
        return;
      }
    }
    if (!valid(generation)) return;
    mavros_msgs::SetMode srv;
    srv.request.custom_mode = task == Task::LAND ? "AUTO.LAND" : "OFFBOARD";
    if (mode_.waitForExistence(timeout) && valid(generation) && mode_.call(srv) && srv.response.mode_sent) {
      ROS_INFO("[uav_ctrl] Requested %s.", srv.request.custom_mode.c_str());
    } else if (valid(generation)) {
      ROS_WARN("[uav_ctrl] %s request rejected or unavailable.", srv.request.custom_mode.c_str());
    }
  }

  void run() {
    std::unique_lock<std::mutex> lock(mu_);
    for (;;) {
      cv_.wait(lock, [this] { return stop_ || pending_; });
      if (stop_) return;
      const auto task = allowed_;
      const auto generation = generation_;
      busy_ = true;
      pending_ = false;
      lock.unlock();
      execute(task, generation);
      lock.lock();
      busy_ = false;
    }
  }

  ros::ServiceClient arm_, mode_, land_;
  std::mutex mu_;
  std::condition_variable cv_;
  bool pending_ = false, busy_ = false, stop_ = false;
  uint64_t generation_ = 0;
  Task allowed_ = Task::NONE;
  ros::SteadyTime until_;
  ros::Time ros_until_;
  std::thread thread_;
};
}  // namespace uav_ctrl
