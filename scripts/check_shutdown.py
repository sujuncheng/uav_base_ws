"""Read-only interlock for Ctrl+C in the physical platform terminal."""
from queue import Empty, Queue
import sys

import rospy
from mavros_msgs.msg import State


def check_disarmed():
    rospy.init_node("uav_platform_stop_check", anonymous=True)
    if rospy.get_param("/use_sim_time", False) is not False:
        raise RuntimeError("实机不能使用仿真时钟")

    # MAVROS latches /mavros/state. Wait for a heartbeat newer than this check,
    # so a cached disarmed message cannot authorize a shutdown after link loss.
    since = rospy.Time.now()
    fresh = Queue()

    def receive(msg):
        if msg.header.stamp > since:
            fresh.put(msg)

    sub = rospy.Subscriber("/mavros/state", State, receive, queue_size=1)
    try:
        try:
            state = fresh.get(timeout=3.0)
        except Empty:
            raise RuntimeError("未收到新的 /mavros/state，无法确认飞控已上锁") from None
        age = (rospy.Time.now() - state.header.stamp).to_sec()
        if not -0.1 <= age <= 1.0 or rospy.is_shutdown():
            raise RuntimeError("飞控状态时间戳异常或已过期")
        if not state.connected:
            raise RuntimeError("飞控连接已断开，无法确认上锁状态")
        if state.armed:
            raise RuntimeError("飞控仍处于解锁状态")
    finally:
        sub.unregister()


if __name__ == "__main__":
    try:
        check_disarmed()
    except Exception as exc:
        sys.exit("[WARN] 飞控退出检查未通过，%s" % exc)
