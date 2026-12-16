#!/usr/bin/env python3
"""共享的启动预检。使用墙钟截止时间，避免等待未就绪的 /clock。"""
import math
import sys
import time

import rospy
import yaml
from geometry_msgs.msg import PoseStamped, TwistStamped
from mavros_msgs.msg import State
from nav_msgs.msg import Odometry


def valid_pose(pose):
    p, q = pose.position, pose.orientation
    return (all(math.isfinite(v) for v in (p.x, p.y, p.z, q.x, q.y, q.z, q.w))
            and q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w > 1e-6)


def main(profile, config):
    sim = profile == "sim"
    with open(config, encoding="utf8") as stream:
        cfg = yaml.safe_load(stream)
    rospy.init_node("uav_base_preflight", anonymous=True)
    if rospy.get_param("/use_sim_time", False) != sim:
        raise RuntimeError("ROS clock does not match the requested profile")
    # name -> (type, minimum count, expiry, validation)
    inputs = {
        "/mavros/state": (State, 1, cfg["state_timeout"], lambda m: m.connected),
        "/mavros/local_position/pose": (
            PoseStamped, 5, cfg["pose_timeout"],
            lambda m: m.header.frame_id == "map" and valid_pose(m.pose)),
        "/mavros/local_position/velocity_local": (
            TwistStamped, 3, cfg["pose_timeout"],
            lambda m: all(math.isfinite(v) for v in (m.twist.linear.x, m.twist.linear.y, m.twist.linear.z)))
    }
    if profile == "physical" and cfg["use_ext_odom"]:
        inputs[cfg["ext_odom_topic"]] = (
            Odometry, 2, cfg["ext_odom_timeout"],
            lambda m: m.header.frame_id == "camera_init" and m.child_frame_id == "body"
            and valid_pose(m.pose.pose))
    samples = {key: (0, rospy.Time(), 0.0) for key in inputs}

    def record(msg, key):
        _, _, ttl, valid = inputs[key]
        count, prev, receipt = samples[key]
        stamp = msg.header.stamp
        age = (rospy.Time.now() - stamp).to_sec()
        if stamp > prev and -cfg["stamp_tolerance"] <= age <= ttl and valid(msg):
            if time.monotonic() - receipt > ttl:
                count = 0
            samples[key] = (count + 1, stamp, time.monotonic())

    subscribers = [rospy.Subscriber(k, v[0], record, callback_args=k, queue_size=2)
                   for k, v in inputs.items()]
    deadline = time.monotonic() + (45 if sim else 8)
    while not rospy.is_shutdown():
        missing = [key for key, (_, n, ttl, _) in inputs.items()
                   if samples[key][0] < n or time.monotonic() - samples[key][2] > ttl]
        if not missing:
            print("[INFO] 有效数据流", ", ".join(inputs))
            return 0
        if time.monotonic() >= deadline:
            print("[ERROR] 数据缺失或帧、时间戳不符", ", ".join(missing), file=sys.stderr)
            break
        time.sleep(0.05)
    for sub in subscribers:
        sub.unregister()
    return 1


if __name__ == "__main__":
    sys.exit(main(*sys.argv[1:]))
