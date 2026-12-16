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
    norm = q.x*q.x + q.y*q.y + q.z*q.z + q.w*q.w
    return all(math.isfinite(v) for v in (p.x, p.y, p.z, norm)) and norm > 1e-6


def main(profile, config):
    if profile not in ("sim", "physical", "no_odom"):
        raise ValueError("Unknown preflight profile")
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
        source = rospy.resolve_name(cfg["ext_odom_topic"])
        output = rospy.resolve_name(cfg.get("bridge_odom_topic", "/mavros/odometry/out"))
        if source == output or source in inputs or output in inputs:
            raise ValueError("Odometry topics must be distinct")
        inputs[output] = (
            Odometry, 2, cfg["ext_odom_timeout"],
            lambda m: m.header.frame_id == "odom" and m.child_frame_id == "base_link"
            and valid_pose(m.pose.pose)
            and all(math.isfinite(v) and (i % 7 != 0 or v >= 0)
                    for i, v in enumerate(m.pose.covariance)))
        inputs[source] = (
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
        now, wall = rospy.Time.now(), time.monotonic()
        missing = []
        for key, (_, n, ttl, _) in inputs.items():
            count, stamp, receipt = samples[key]
            if (count < n or wall - receipt >= ttl
                    or not -cfg["stamp_tolerance"] <= (now - stamp).to_sec() < ttl):
                missing.append(key)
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
