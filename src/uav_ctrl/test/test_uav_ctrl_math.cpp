#include <cmath>
#include <limits>

#include <gtest/gtest.h>

#include "uav_ctrl/uav_ctrl_math.hpp"

using namespace uav_ctrl::math;

TEST(UavCtrlMathTest, WrapAngleHandlesBoundariesAndNonFinite) {
  EXPECT_NEAR(wrapAngle(0.0), 0.0, 1e-9);
  EXPECT_NEAR(wrapAngle(M_PI), M_PI, 1e-9);
  EXPECT_NEAR(wrapAngle(-M_PI), -M_PI, 1e-9);
  EXPECT_NEAR(wrapAngle(3.0 * M_PI / 2.0), -M_PI / 2.0, 1e-9);
  EXPECT_NEAR(wrapAngle(-3.0 * M_PI / 2.0), M_PI / 2.0, 1e-9);
  EXPECT_NEAR(wrapAngle(5.0 * M_PI + 0.2), -M_PI + 0.2, 1e-9);
  EXPECT_DOUBLE_EQ(wrapAngle(std::numeric_limits<double>::quiet_NaN()), 0.0);
  EXPECT_DOUBLE_EQ(wrapAngle(std::numeric_limits<double>::infinity()), 0.0);
}

TEST(UavCtrlMathTest, QuatToYawAndZeroGuard) {
  geometry_msgs::Quaternion q;
  EXPECT_TRUE(isQuatZero(q));
  EXPECT_DOUBLE_EQ(quatToYaw(q), 0.0);

  // +90 deg
  q.z = std::sin(M_PI / 4.0);
  q.w = std::cos(M_PI / 4.0);
  EXPECT_FALSE(isQuatZero(q));
  EXPECT_NEAR(quatToYaw(q), M_PI / 2.0, 1e-9);

  // Unnormalized quaternion representing -90 deg
  q.z = -2.0 * std::sin(M_PI / 4.0);
  q.w =  2.0 * std::cos(M_PI / 4.0);
  EXPECT_NEAR(quatToYaw(q), -M_PI / 2.0, 1e-9);

  // NaN protection
  q.w = std::numeric_limits<double>::quiet_NaN();
  EXPECT_DOUBLE_EQ(quatToYaw(q), 0.0);
}

TEST(UavCtrlMathTest, FiniteValidation) {
  geometry_msgs::Pose p;
  p.orientation.w = 1.0;
  EXPECT_TRUE(isPoseFinite(p));
  p.position.z = std::numeric_limits<double>::quiet_NaN();
  EXPECT_FALSE(isPoseFinite(p));

  geometry_msgs::Twist t;
  EXPECT_TRUE(isTwistFinite(t));
  t.angular.z = std::numeric_limits<double>::infinity();
  EXPECT_FALSE(isTwistFinite(t));
}

TEST(UavCtrlMathTest, FrameIdWhitelists) {
  EXPECT_TRUE(isValidPoseFrameId(""));
  EXPECT_TRUE(isValidPoseFrameId("takeoff"));
  EXPECT_TRUE(isValidPoseFrameId("map"));
  EXPECT_FALSE(isValidPoseFrameId("Map"));
  EXPECT_FALSE(isValidPoseFrameId("world"));
  EXPECT_FALSE(isValidPoseFrameId("odom"));

  EXPECT_TRUE(isValidVelFrameId(""));
  EXPECT_TRUE(isValidVelFrameId("map"));
  EXPECT_TRUE(isValidVelFrameId("base_link"));
  EXPECT_TRUE(isValidVelFrameId("body"));
  EXPECT_FALSE(isValidVelFrameId("FLU"));
  EXPECT_FALSE(isValidVelFrameId("base"));
}

TEST(UavCtrlMathTest, GeofenceChecks) {
  Geofence fence;
  fence.enable = true;
  fence.x_min = -5.0; fence.x_max = 5.0;
  fence.y_min = -4.0; fence.y_max = 4.0;
  fence.z_min = -0.5; fence.z_max = 3.0;

  EXPECT_TRUE(fence.contains(0.0, 0.0, 1.0));
  EXPECT_TRUE(fence.contains(5.0, -4.0, 3.0));
  EXPECT_FALSE(fence.contains(5.01, 0.0, 1.0));
  EXPECT_FALSE(fence.contains(0.0, -4.01, 1.0));
  EXPECT_FALSE(fence.contains(0.0, 0.0, 3.01));

  fence.enable = false;
  EXPECT_TRUE(fence.contains(100.0, -100.0, 50.0));
}

TEST(UavCtrlMathTest, CarrotPositionCoordinatedSpeedAndTaper) {
  // 1. 水平与垂直协同限速：目标 (3, 0, 3)，v_xy=0.6, v_z=0.3 -> 受 Z 轴限制 (t_req = 10s)
  const auto res1 = stepCarrotPosition(
      0.0, 0.0, 0.0,
      0.0, 0.0, 0.0,
      3.0, 0.0, 3.0,
      0.6, 0.3, 0.6, 0.1);
  EXPECT_NEAR(res1.vx_ff, 0.3, 1e-6);
  EXPECT_NEAR(res1.vy_ff, 0.0, 1e-6);
  EXPECT_NEAR(res1.vz_ff, 0.3, 1e-6);
  EXPECT_NEAR(res1.cmd_x, 0.03, 1e-6);
  EXPECT_NEAR(res1.cmd_z, 0.03, 1e-6);

  // 2. Carrot 领先衰减：max_carrot_dist=0.6，taper_start=0.3，当领先 0.45m 时 lead_scale=0.5
  const auto res2 = stepCarrotPosition(
      0.0, 0.0, 0.0,
      0.45, 0.0, 0.0,
      10.0, 0.0, 0.0,
      0.6, 0.35, 0.6, 0.1);
  EXPECT_NEAR(res2.lead_scale, 0.5, 1e-6);
  EXPECT_NEAR(res2.vx_ff, 0.3, 1e-6);

  // 3. 落后超过 max_carrot_dist 时停止推进且速度前馈归零
  const auto res3 = stepCarrotPosition(
      0.0, 0.0, 0.0,
      0.7, 0.0, 0.0,
      10.0, 0.0, 0.0,
      0.6, 0.35, 0.6, 0.1);
  EXPECT_NEAR(res3.lead_scale, 0.0, 1e-9);
  EXPECT_DOUBLE_EQ(res3.cmd_x, 0.7);
  EXPECT_DOUBLE_EQ(res3.vx_ff, 0.0);

  // 4. 接近终点最后一步直接精准对齐目标
  const auto res4 = stepCarrotPosition(
      1.0, 0.0, 1.0,
      0.99, 0.0, 1.0,
      1.0, 0.0, 1.0,
      0.6, 0.35, 0.6, 0.1);
  EXPECT_DOUBLE_EQ(res4.cmd_x, 1.0);
  EXPECT_DOUBLE_EQ(res4.vx_ff, 0.0);
}

TEST(UavCtrlMathTest, YawSmoothShortestPathAcrossPi) {
  const double rate = degToRad(30.0);  // 30 deg/s
  const double dt = 0.5;               // 15 deg per step

  // 从 +170° 转到 -170°（最短路径应顺着 +方向跨过 ±180°，走 +15° 到 -175°）
  const double next = stepYawSmooth(degToRad(170.0), degToRad(-170.0), rate, dt);
  EXPECT_NEAR(next, degToRad(-175.0), 1e-6);

  // 剩余角度小于单步限幅时直接到位
  const double final_yaw = stepYawSmooth(next, degToRad(-170.0), rate, dt);
  EXPECT_NEAR(final_yaw, degToRad(-170.0), 1e-6);
}

TEST(UavCtrlMathTest, VectorLimitPreservesDirection) {
  const auto v = limitHorizontal(0.8, -0.8, 0.8);
  EXPECT_NEAR(std::hypot(v.first, v.second), 0.8, 1e-9);
  EXPECT_DOUBLE_EQ(v.first, -v.second);
  EXPECT_DOUBLE_EQ(limitHorizontal(0.2, 0.1, 0.8).first, 0.2);
  EXPECT_DOUBLE_EQ(limitHorizontal(0, 0, 0.8).second, 0);
}

TEST(UavCtrlMathTest, BrakingApproachesGoalWithoutStalling) {
  EXPECT_DOUBLE_EQ(brakingScale(1, 0, 0, 0.5), 1);
  EXPECT_NEAR(brakingScale(0, 0.25, 0, 0.5), 0.5, 1e-9);
  EXPECT_GT(brakingScale(0, 0, 0, 0.5), 0);
}

int main(int argc, char** argv) {
  testing::InitGoogleTest(&argc, argv);
  return RUN_ALL_TESTS();
}
