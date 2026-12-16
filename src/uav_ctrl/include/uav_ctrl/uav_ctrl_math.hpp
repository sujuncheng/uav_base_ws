#ifndef UAV_CTRL_MATH_HPP
#define UAV_CTRL_MATH_HPP

#include <algorithm>
#include <cmath>
#include <string>
#include <utility>

#include <geometry_msgs/Pose.h>
#include <geometry_msgs/Quaternion.h>
#include <geometry_msgs/Twist.h>

namespace uav_ctrl {
namespace math {

inline bool isPoseFinite(const geometry_msgs::Pose& p) {
  return std::isfinite(p.position.x) && std::isfinite(p.position.y) && std::isfinite(p.position.z) &&
         std::isfinite(p.orientation.x) && std::isfinite(p.orientation.y) &&
         std::isfinite(p.orientation.z) && std::isfinite(p.orientation.w);
}

inline bool isTwistFinite(const geometry_msgs::Twist& t) {
  return std::isfinite(t.linear.x) && std::isfinite(t.linear.y) && std::isfinite(t.linear.z) &&
         std::isfinite(t.angular.z);
}

inline bool isQuatZero(const geometry_msgs::Quaternion& q) {
  return (q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w) < 1e-6;
}

inline double quatToYaw(const geometry_msgs::Quaternion& q) {
  const double norm = std::sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w);
  if (!std::isfinite(norm) || norm < 1e-6) {
    return 0.0;
  }
  const double x = q.x / norm;
  const double y = q.y / norm;
  const double z = q.z / norm;
  const double w = q.w / norm;
  const double siny_cosp = 2.0 * (w * z + x * y);
  const double cosy_cosp = 1.0 - 2.0 * (y * y + z * z);
  const double yaw = std::atan2(siny_cosp, cosy_cosp);
  return std::isfinite(yaw) ? yaw : 0.0;
}

inline double degToRad(double deg) {
  return deg * M_PI / 180.0;
}

inline double wrapAngle(double rad) {
  if (!std::isfinite(rad)) {
    return 0.0;
  }
  while (rad > M_PI) rad -= 2.0 * M_PI;
  while (rad < -M_PI) rad += 2.0 * M_PI;
  return rad;
}

inline double clampVal(double v, double lo, double hi) {
  return std::max(lo, std::min(v, hi));
}

inline bool isValidPoseFrameId(const std::string& frame_id) {
  return frame_id.empty() || frame_id == "takeoff" || frame_id == "map";
}

inline bool isValidVelFrameId(const std::string& frame_id) {
  return frame_id.empty() || frame_id == "map" || frame_id == "base_link" || frame_id == "body";
}

// Limit the horizontal vector without changing its direction.
inline std::pair<double, double> limitHorizontal(double x, double y, double limit) {
  const double norm = std::hypot(x, y);
  const double scale = norm > limit ? limit / norm : 1.0;
  return {x * scale, y * scale};
}

inline double brakingScale(double dx, double dy, double dz, double distance) {
  const double remaining = std::hypot(std::hypot(dx, dy), dz);
  return clampVal(remaining / distance, 0.08, 1.0);
}

struct Geofence {
  bool enable = true;
  double x_min = -10.0;
  double x_max =  10.0;
  double y_min = -10.0;
  double y_max =  10.0;
  double z_min =  -0.5;
  double z_max =   5.0;

  bool contains(double x, double y, double z) const {
    if (!enable) return true;
    return (x >= x_min && x <= x_max &&
            y >= y_min && y <= y_max &&
            z >= z_min && z <= z_max);
  }
};

struct CarrotStepResult {
  double cmd_x = 0.0;
  double cmd_y = 0.0;
  double cmd_z = 0.0;
  double vx_ff = 0.0;
  double vy_ff = 0.0;
  double vz_ff = 0.0;
  double carrot_lead = 0.0;
  double lead_scale = 1.0;
};

/**
 * @brief 水平/垂直协同限速 + Carrot 领先距离平滑线性衰减单步推进
 */
inline CarrotStepResult stepCarrotPosition(double cur_x, double cur_y, double cur_z,
                                           double cmd_x, double cmd_y, double cmd_z,
                                           double goal_x, double goal_y, double goal_z,
                                           double cruise_speed_xy, double cruise_speed_z,
                                           double max_carrot_dist, double dt) {
  CarrotStepResult out;
  out.cmd_x = cmd_x;
  out.cmd_y = cmd_y;
  out.cmd_z = cmd_z;

  out.carrot_lead = std::sqrt(
      (cmd_x - cur_x) * (cmd_x - cur_x) +
      (cmd_y - cur_y) * (cmd_y - cur_y) +
      (cmd_z - cur_z) * (cmd_z - cur_z));

  const double taper_start = 0.5 * max_carrot_dist;
  double lead_scale = 1.0;
  if (out.carrot_lead > taper_start && max_carrot_dist > taper_start) {
    lead_scale = std::max(0.0, 1.0 - (out.carrot_lead - taper_start) / (max_carrot_dist - taper_start));
  }
  out.lead_scale = lead_scale;

  if (lead_scale > 1e-3 && dt > 0.0) {
    const double dx = goal_x - cmd_x;
    const double dy = goal_y - cmd_y;
    const double dz = goal_z - cmd_z;
    const double dxy = std::hypot(dx, dy);

    const double v_xy_eff = cruise_speed_xy * lead_scale;
    const double v_z_eff  = cruise_speed_z  * lead_scale;
    const double t_req = std::max(dxy / v_xy_eff, std::fabs(dz) / v_z_eff);

    if (t_req > dt && t_req > 1e-4) {
      const double alpha = dt / t_req;
      out.cmd_x = cmd_x + dx * alpha;
      out.cmd_y = cmd_y + dy * alpha;
      out.cmd_z = cmd_z + dz * alpha;
      out.vx_ff = dx / t_req;
      out.vy_ff = dy / t_req;
      out.vz_ff = dz / t_req;
    } else {
      out.cmd_x = goal_x;
      out.cmd_y = goal_y;
      out.cmd_z = goal_z;
    }
  }
  return out;
}

/**
 * @brief 偏航角最短角平滑推进
 */
inline double stepYawSmooth(double cmd_yaw, double goal_yaw, double max_yaw_rate, double dt) {
  const double yaw_step = std::max(0.0, max_yaw_rate * dt);
  const double yaw_diff = wrapAngle(goal_yaw - cmd_yaw);
  if (std::fabs(yaw_diff) > yaw_step) {
    return wrapAngle(cmd_yaw + std::copysign(yaw_step, yaw_diff));
  }
  return wrapAngle(goal_yaw);
}

}  // namespace math
}  // namespace uav_ctrl

#endif  // UAV_CTRL_MATH_HPP
