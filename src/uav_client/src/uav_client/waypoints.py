import time
import threading
import math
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
        if not isinstance(wp, (list, tuple)) or len(wp) not in (3, 4):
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


def validate_mission(waypoints, frame_id="map", startup_timeout=90.0, waypoint_timeout=45.0,
                     landing_timeout=60.0):
    """Validate the complete input before registering a goal publisher."""
    times = tuple(map(_to_finite_float, (startup_timeout, waypoint_timeout, landing_timeout)))
    if frame_id not in ("map", "takeoff") or min(times) <= 0 or not math.isfinite(sum(times)):
        raise ValueError("Invalid frame or timeout")
    return (_parse_waypoints(waypoints), frame_id, *times)


def run_waypoints_and_land(waypoints, **options):
    """Run a sequence and confirm landing. A timeout or interruption returns False."""
    session = _Session(*validate_mission(waypoints, **options))
    try:
        return session.run()
    finally:
        session.close()


def _bounded(operation, deadline):
    """Limit client waiting, not the lifetime of a request already on the wire."""
    done = threading.Event()
    result = []

    def invoke():
        try:
            if not rospy.is_shutdown() and time.monotonic() < deadline:
                result.append(operation())
        except (rospy.ROSException, rospy.ServiceException, OSError) as exc:
            rospy.logwarn("[mission] Landing RPC failed: %s", exc)
        finally:
            done.set()

    threading.Thread(target=invoke, daemon=True).start()
    while not rospy.is_shutdown() and time.monotonic() < deadline:
        if done.wait(0.01):
            return bool(result and result[0] and time.monotonic() < deadline)
    return False


class _Session:
    def __init__(self, waypoints, frame_id, startup_timeout, waypoint_timeout, landing_timeout):
        self.ready = False
        self.reached_stamp = rospy.Time(0)
        self.rejected_stamp = rospy.Time(0)
        self.ctrl_state = ""
        self._prev_stamp = rospy.Time(0)

        self.frame_id = frame_id
        self.waypoints = waypoints
        self.startup_timeout = startup_timeout
        self.waypoint_timeout = waypoint_timeout
        self.landing_timeout = landing_timeout
        self.status_time = self.ready_time = 0.0
        self.accepted_stamp = self.cancelled_stamp = rospy.Time(0)
        self.receipts = [
            rospy.Subscriber("/uav_ctrl/" + field, Time,
                             lambda msg, attr=field: setattr(self, attr, msg.data), queue_size=10)
            for field in ("accepted_stamp", "reached_stamp", "rejected_stamp", "cancelled_stamp")
        ]
        self.ready_sub = rospy.Subscriber("/uav_ctrl/ready", Bool, self._ready_cb, queue_size=1)
        self.state_sub = rospy.Subscriber("/uav_ctrl/state", String, self._state_cb, queue_size=1)
        self.pose_pub = rospy.Publisher("/uav_ctrl/cmd_pose", PoseStamped, queue_size=1)
        self.heartbeat = rospy.Publisher("/uav_ctrl/goal_heartbeat", Time, queue_size=1)
        self.land_srv = rospy.ServiceProxy("/uav_ctrl/land", Trigger)

    def close(self):
        for topic in self.receipts + [self.ready_sub, self.state_sub, self.pose_pub, self.heartbeat]:
            topic.unregister()
        self.land_srv.close()

    def _ready_cb(self, msg):
        self.ready = msg.data
        self.ready_time = time.monotonic()

    def _state_cb(self, msg):
        self.ctrl_state = msg.data
        self.status_time = time.monotonic()

    def fresh(self):
        return time.monotonic() - min(self.status_time, self.ready_time) < 1

    def failed(self):
        return self.ctrl_state in ("RELEASED", "DISARMED", "LAND_FAILED", "LINK_LOST")

    def _next_unique_stamp(self):
        stamp = rospy.Time.now()
        if stamp <= self._prev_stamp:
            stamp = self._prev_stamp + rospy.Duration(0, 1)
        self._prev_stamp = stamp
        return stamp

    def _make_waypoint(self, wp):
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
        return msg

    def run(self):
        deadline = time.monotonic() + self.startup_timeout
        while not rospy.is_shutdown():
            if self.failed() or self.ctrl_state == "LANDED" or time.monotonic() > deadline:
                rospy.logerr("[mission] Controller unavailable (%s)", self.ctrl_state)
                return False
            if (self.fresh() and self.ready and self.ctrl_state == "HOVER"
                    and self.pose_pub.get_num_connections() and self.heartbeat.get_num_connections()
                    and all(sub.get_num_connections() for sub in self.receipts)):
                break
            time.sleep(0.1)

        timed_out = False
        for idx, wp in enumerate(self.waypoints):
            if (rospy.is_shutdown() or not self.fresh() or not self.ready or
                    (not idx and self.ctrl_state != "HOVER") or
                    (idx and (self.ctrl_state != "POSE_CTRL" or self.cancelled_stamp == self._prev_stamp))):
                return False
            message = self._make_waypoint(wp)
            stamp = message.header.stamp
            retries = 0
            self.pose_pub.publish(message)
            sent = time.monotonic()
            rospy.loginfo("[mission] Waypoint %d/%d", idx + 1, len(self.waypoints))
            while not rospy.is_shutdown():
                if (not self.fresh() or not self.ready or self.ctrl_state == "VEL_CTRL"
                        or stamp in (self.cancelled_stamp, self.rejected_stamp)):
                    rospy.logerr("[mission] Goal cancelled, rejected or interrupted (%s)", self.ctrl_state)
                    return False
                self.heartbeat.publish(Time(data=stamp))
                if self.accepted_stamp != stamp:
                    elapsed = time.monotonic() - sent
                    if (retries < 2 and (retries + 1) * 0.3 <= elapsed < min(0.9, self.waypoint_timeout)
                            and self.ctrl_state == "HOVER"):
                        retries += 1
                        self.pose_pub.publish(message)
                    if elapsed > 2:
                        rospy.logerr("[mission] No goal acceptance")
                        return False
                elif self.reached_stamp == stamp and self.ctrl_state == "POSE_CTRL":
                    rospy.loginfo("[mission] Reached waypoint %d/%d", idx + 1, len(self.waypoints))
                    break
                if time.monotonic() - sent > self.waypoint_timeout:
                    rospy.logerr("[mission] Waypoint timeout")
                    if self.accepted_stamp != stamp:
                        return False
                    timed_out = True
                    break
                time.sleep(0.1)
            if timed_out:
                break
        if rospy.is_shutdown():
            return False
        deadline = time.monotonic() + self.landing_timeout
        discovery = min(2.0, self.landing_timeout)

        def available():
            rospy.wait_for_service("/uav_ctrl/land", timeout=discovery)
            return True

        if not _bounded(available, min(deadline, time.monotonic() + discovery)):
            return False
        if (not self.fresh() or not self.ready or self.ctrl_state != "POSE_CTRL"
                or self.cancelled_stamp == self._prev_stamp):
            return False
        if not _bounded(lambda: self.land_srv().success, min(deadline, time.monotonic() + 2.0)):
            rospy.logerr("[mission] Landing request rejected or unconfirmed. Check controller status.")
            return False
        while not rospy.is_shutdown() and time.monotonic() < deadline:
            if not self.fresh() or self.failed():
                break
            if self.ctrl_state == "LANDED":
                return not timed_out
            time.sleep(0.1)
        rospy.logerr("[mission] Landing unconfirmed (%s)", self.ctrl_state)
        return False
