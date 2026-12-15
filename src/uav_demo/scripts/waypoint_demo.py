#!/usr/bin/env python3
"""极简上层任务模板（Python 版，零 MAVROS 样板、零竞态、防越界/卡死死锁）.

通过标准 ROS 话题对接底层 uav_ctrl 节点，业务开发只需专注航点、识别与投放：
  订阅: /uav_ctrl/ready (Bool), /uav_ctrl/reached_stamp (Time),
        /uav_ctrl/rejected_stamp (Time), /uav_ctrl/state (String)
  发布: /uav_ctrl/cmd_pose (PoseStamped)  [视觉伺服可发 /uav_ctrl/cmd_vel]
  服务: /uav_ctrl/land (Trigger)          [舵机投放可发 /arduino_ros]
"""

import math
import sys
import rospy
from geometry_msgs.msg import PoseStamped
from std_msgs.msg import Bool, String, Time
from std_srvs.srv import Trigger


def _to_finite_float(val):
    if isinstance(val, bool) or not isinstance(val, (int, float)):
        raise ValueError("not a number")
    out = float(val)
    if not math.isfinite(out):
        raise ValueError("non-finite")
    return out


def _parse_waypoints(raw_list):
    if not isinstance(raw_list, list) or len(raw_list) == 0:
        raise ValueError("Parameter ~waypoints is missing, not a list, or empty.")
    parsed = []
    for idx, wp in enumerate(raw_list):
        if not isinstance(wp, (list, tuple)) or len(wp) < 3:
            raise ValueError("Invalid waypoint at index %d: expected [x, y, z] or [x, y, z, yaw_deg]." % idx)
        try:
            x = _to_finite_float(wp[0])
            y = _to_finite_float(wp[1])
            z = _to_finite_float(wp[2])
            yaw_deg = _to_finite_float(wp[3]) if len(wp) >= 4 else None
        except ValueError as exc:
            raise ValueError("Invalid numeric field in waypoint index %d: %s" % (idx, exc))
        parsed.append((x, y, z, yaw_deg))
    return parsed


class WaypointMission:
    def __init__(self):
        self.ready = False
        self.reached_stamp = rospy.Time(0)
        self.rejected_stamp = rospy.Time(0)
        self.ctrl_state = ""
        self._prev_stamp = rospy.Time(0)

        self.frame_id = str(rospy.get_param("~frame_id", "takeoff"))
        self.waypoint_timeout = float(rospy.get_param("~waypoint_timeout", 45.0))
        self.abort_on_interrupt = bool(rospy.get_param("~abort_on_interrupt", True))
        self.raw_waypoints = rospy.get_param("~waypoints", [])

        rospy.Subscriber("/uav_ctrl/ready", Bool, self._ready_cb, queue_size=10)
        rospy.Subscriber("/uav_ctrl/reached_stamp", Time, self._reached_cb, queue_size=10)
        rospy.Subscriber("/uav_ctrl/rejected_stamp", Time, self._rejected_cb, queue_size=10)
        rospy.Subscriber("/uav_ctrl/state", String, self._state_cb, queue_size=10)
        self.pose_pub = rospy.Publisher("/uav_ctrl/cmd_pose", PoseStamped, queue_size=10)
        self.land_srv = rospy.ServiceProxy("/uav_ctrl/land", Trigger)

    def _ready_cb(self, msg):
        self.ready = msg.data

    def _reached_cb(self, msg):
        self.reached_stamp = msg.data

    def _rejected_cb(self, msg):
        self.rejected_stamp = msg.data

    def _state_cb(self, msg):
        self.ctrl_state = msg.data

    def _next_unique_stamp(self):
        stamp = rospy.Time.now()
        if stamp <= self._prev_stamp:
            stamp = self._prev_stamp + rospy.Duration(0, 1)
        self._prev_stamp = stamp
        return stamp

    def _send_waypoint(self, wp):
        x, y, z, yaw_deg = wp
        stamp = self._next_unique_stamp()
        msg = PoseStamped()
        msg.header.stamp = stamp
        msg.header.frame_id = self.frame_id
        msg.pose.position.x = x
        msg.pose.position.y = y
        msg.pose.position.z = z
        if yaw_deg is not None:
            half = math.radians(yaw_deg) * 0.5
            msg.pose.orientation.z = math.sin(half)
            msg.pose.orientation.w = math.cos(half)
        # 未指定 yaw 时四元数保持全 0，由 uav_ctrl 自动锁定起飞航向
        self.pose_pub.publish(msg)
        return stamp

    def run(self):
        if self.frame_id not in ("", "takeoff", "map"):
            rospy.logerr("[mission] Invalid ~frame_id='%s' (allowed: '', 'takeoff', 'map').", self.frame_id)
            return False

        try:
            waypoints = _parse_waypoints(self.raw_waypoints)
        except ValueError as exc:
            rospy.logerr("[mission] %s", str(exc))
            return False

        rate = rospy.Rate(10.0)

        # 1. 等待底层 uav_ctrl 进入 OFFBOARD 就绪状态且订阅已连接
        rospy.loginfo(
            "[mission] Loaded %d waypoints (frame='%s', timeout=%.1fs, abort_on_interrupt=%s). Waiting for /uav_ctrl/ready...",
            len(waypoints),
            self.frame_id,
            self.waypoint_timeout,
            self.abort_on_interrupt,
        )
        while not rospy.is_shutdown() and (not self.ready or self.pose_pub.get_num_connections() == 0):
            rate.sleep()

        # 2. 依次执行所有航点（零 sleep、时间戳回执防竞态、超时与中断保护防死锁）
        mission_aborted = False
        for idx, wp in enumerate(waypoints):
            if rospy.is_shutdown() or mission_aborted:
                break
            rospy.loginfo("[mission] Waypoint %d/%d -> (%.2f, %.2f, %.2f)", idx + 1, len(waypoints), wp[0], wp[1], wp[2])
            cmd_stamp = self._send_waypoint(wp)
            wp_start_time = rospy.Time.now()
            last_send_time = wp_start_time
            was_paused = False

            while not rospy.is_shutdown():
                if self.reached_stamp == cmd_stamp:
                    rospy.loginfo("[mission] Reached waypoint %d/%d.", idx + 1, len(waypoints))
                    break
                if self.rejected_stamp == cmd_stamp:
                    rospy.logerr(
                        "[mission] Waypoint %d/%d REJECTED by uav_ctrl (outside geofence or invalid)! Aborting mission.",
                        idx + 1,
                        len(waypoints),
                    )
                    mission_aborted = True
                    break
                if self.waypoint_timeout > 0.0 and (rospy.Time.now() - wp_start_time).to_sec() > self.waypoint_timeout:
                    rospy.logerr(
                        "[mission] Waypoint %d/%d TIMED OUT (> %.1f s)! Aborting mission.",
                        idx + 1,
                        len(waypoints),
                        self.waypoint_timeout,
                    )
                    mission_aborted = True
                    break

                if not self.ready:
                    if self.abort_on_interrupt:
                        rospy.logwarn(
                            "[mission] uav_ctrl interrupted (%s). Aborting mission (will not auto-resume).",
                            self.ctrl_state,
                        )
                        mission_aborted = True
                        break
                    was_paused = True
                    rospy.logwarn_throttle(2.0, "[mission] uav_ctrl paused (%s), waiting to resume...", self.ctrl_state)
                elif was_paused or (self.ctrl_state == "HOVER" and (rospy.Time.now() - last_send_time).to_sec() > 1.0):
                    was_paused = False
                    rospy.loginfo("[mission] Resending waypoint %d/%d.", idx + 1, len(waypoints))
                    cmd_stamp = self._send_waypoint(wp)
                    wp_start_time = rospy.Time.now()
                    last_send_time = wp_start_time
                rate.sleep()

        # 3. 航点完成或遇越界/超时中止，请求底层安全降落并等待降落/让权完成
        if not rospy.is_shutdown() and self.ready:
            rospy.loginfo("[mission] %s Calling /uav_ctrl/land...", "Mission aborted." if mission_aborted else "Mission complete.")
            try:
                rospy.wait_for_service("/uav_ctrl/land", timeout=2.0)
                res = self.land_srv()
                rospy.loginfo("[mission] %s Waiting for landing to finish...", res.message)
                rospy.sleep(0.5)
                while not rospy.is_shutdown() and self.ctrl_state in ("LANDING", "FAILSAFE"):
                    rate.sleep()
            except (rospy.ServiceException, rospy.ROSException) as exc:
                rospy.logwarn("[mission] Failed to call /uav_ctrl/land: %s", str(exc))

        return not mission_aborted


def main():
    rospy.init_node("waypoint_demo_py")
    ok = WaypointMission().run()
    if not ok:
        sys.exit(1)


if __name__ == "__main__":
    main()
