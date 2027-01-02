#pragma once

#include <cmath>

namespace uav_ctrl {
// Inputs are elapsed seconds from the start of one continuously owned descent.
// Ground events are counted by FCU message stamp, never by control loop ticks.
class TouchdownGate {
 public:
  void reset() { *this = TouchdownGate{}; }

  void observe(double stamp, bool on_ground) {
    if (!std::isfinite(stamp) || stamp <= 0 || stamp <= last_status_) return;
    last_status_ = stamp;
    if (!on_ground) {
      first_ground_ = last_ground_ = -1.;
      return;
    }
    if (first_ground_ < 0) first_ground_ = stamp;
    last_ground_ = stamp;
  }

  void withdraw() {
    first_ground_ = last_ground_ = -1.;
    stationary_since_ = stopped_since_ = -1.;
  }

  // A transient slow pose is useful for limiting descent but can never
  // authorize a disarm. Only PX4 can declare the vehicle on the ground.
  void motion(double stamp, double height, double xy, double speed, double vz, bool level) {
    if (!std::isfinite(stamp) || !std::isfinite(height) || !std::isfinite(xy) ||
        !std::isfinite(speed) || !std::isfinite(vz) || stamp <= 0 || std::abs(height) > .12 ||
        xy > .15 || speed > .10 || !level) {
      withdraw();
      return;
    }
    if (stamp <= last_motion_) return;
    if (std::abs(vz) > .04) {
      stopped_since_ = -1.;
    } else if (stopped_since_ < 0) {
      stopped_since_ = stamp;
    }
    if (stationary_since_ < 0) stationary_since_ = stamp;
    last_motion_ = stamp;
  }

  bool stoppedVertically() const {
    return stopped_since_ >= 0 && last_motion_ - stopped_since_ >= .30;
  }
  bool stationary() const {
    return stationary_since_ >= 0 && last_motion_ - stationary_since_ >= .20;
  }
  bool observedLanding() const { return first_ground_ >= 0 && stationary(); }
  bool canDisarm() const {
    return observedLanding() && stoppedVertically() && last_ground_ - first_ground_ >= .10 &&
           last_motion_ >= first_ground_;
  }

 private:
  double last_status_ = -1., first_ground_ = -1., last_ground_ = -1.;
  double stationary_since_ = -1., stopped_since_ = -1., last_motion_ = -1.;
};
}  // namespace uav_ctrl
