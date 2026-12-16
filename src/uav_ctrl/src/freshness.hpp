#pragma once
#include <ros/time.h>

#include <algorithm>

namespace uav_ctrl {
struct Sample {
  ros::Time stamp;
  ros::SteadyTime receipt;

  bool accept(ros::Time next, double ttl, double skew) {
    const double age = (ros::Time::now() - next).toSec();
    if (next.isZero() || next <= stamp || age < -skew || age > ttl) return false;
    stamp = next;
    receipt = ros::SteadyTime::now();
    return true;
  }

  double remaining(double ttl) const {
    if (stamp.isZero()) return 0;
    return std::max(
        0.0, ttl - std::max((ros::Time::now() - stamp).toSec(), (ros::SteadyTime::now() - receipt).toSec()));
  }
};
}  // namespace uav_ctrl
