#!/usr/bin/env python3
"""Publish raw images, synchronized CameraInfo and optional rectification and TF."""
import math
import time

import cv2
import numpy as np
import rospy
import tf2_ros
import yaml
from cv_bridge import CvBridge, CvBridgeError
from geometry_msgs.msg import TransformStamped
from sensor_msgs.msg import CameraInfo, Image

from uav_cam.capture import capture_options, open_camera
from uav_cam.configuration import camera_file, mount_pose, read_intrinsics


def load_info(path):
    info = CameraInfo()
    if not path:
        return info  # K[0] == 0 表示未标定
    for key, value in read_intrinsics(path).items():
        setattr(info, key, value)
    return info


def rectification_maps(info):
    if not info.K[0]:
        raise ValueError("publish_rectified requires calibrated intrinsics")
    k = np.array(info.K).reshape(3, 3)
    r = np.array(info.R).reshape(3, 3)
    p = np.array(info.P).reshape(3, 4)[:, :3]
    if min(p[0, 0], p[1, 1]) <= 0 or not np.allclose(r.T @ r, np.eye(3), atol=1e-4):
        raise ValueError("Invalid rectification or projection matrix")
    if info.distortion_model == "equidistant" and len(info.D) == 4:
        build_maps = cv2.fisheye.initUndistortRectifyMap
    elif info.distortion_model in ("plumb_bob", "rational_polynomial") and len(info.D) in (4, 5, 8):
        build_maps = cv2.initUndistortRectifyMap
    else:
        raise ValueError("Unsupported distortion model or coefficients")
    return build_maps(k, np.array(info.D), r, p, (info.width, info.height), cv2.CV_16SC2)


def publish_mount(config, frame_id):
    pose = mount_pose(config)
    if pose is None:
        return None
    base, link = config.get("base_frame", "base_link"), config.get("camera_link", "camera_link")
    if not base or not link or len({base, link, frame_id}) != 3:
        raise ValueError("base_frame, camera_link and frame_id must be distinct and non-empty")
    transforms = []
    # camera_link 为前、左、上，光学帧为右、下、前。两者共用光心。
    for parent, child, values in ((base, link, pose), (link, frame_id, [0, 0, 0, -0.5, 0.5, -0.5, 0.5])):
        tf = TransformStamped()
        tf.header.stamp = rospy.Time.now()
        tf.header.frame_id, tf.child_frame_id = parent, child
        t, q = tf.transform.translation, tf.transform.rotation
        t.x, t.y, t.z, q.x, q.y, q.z, q.w = values
        transforms.append(tf)
    broadcaster = tf2_ros.StaticTransformBroadcaster()
    broadcaster.sendTransform(transforms)
    return broadcaster


def main():
    rospy.init_node("uav_cam_node")
    config = rospy.get_param("~", {})
    settings = capture_options(config)
    width, height = settings["width"], settings["height"]
    frame_id = config.get("frame_id", "camera_optical_frame")
    fps = float(config.get("fps", 30))
    if not math.isfinite(fps) or fps <= 0 or not frame_id:
        raise ValueError("Invalid fps or frame_id")
    path = camera_file(config, "calibration_file", "intrinsics.yaml")
    info = load_info(path)
    if info.K[0]:
        rospy.loginfo("Loaded intrinsics %s (%dx%d)", path, info.width, info.height)
    else:
        rospy.logwarn("No calibration supplied. CameraInfo reports an uncalibrated camera.")

    image_topic = config.get("image_topic", "/usb_cam/image_raw")
    info_topic = config.get("info_topic", "/usb_cam/camera_info")
    for key in ("publish_tf", "publish_rectified"):
        if key in config and not isinstance(config[key], bool):
            raise ValueError("%s must be a YAML boolean" % key)
    rectify = config.get("publish_rectified", False)
    rect_topic = config.get("rect_topic", "/usb_cam/image_rect")
    topics = [image_topic, info_topic] + ([rect_topic] if rectify else [])
    if not all(topics) or len({rospy.resolve_name(t) for t in topics}) != len(topics):
        raise ValueError("Camera topics must be distinct")
    maps = rectification_maps(info) if rectify else None
    pub = rospy.Publisher(image_topic, Image, queue_size=1)
    info_pub = rospy.Publisher(info_topic, CameraInfo, queue_size=1)
    rect_pub = rospy.Publisher(rect_topic, Image, queue_size=1) if rectify else None
    # 保留广播器引用，供稍后连接的 TF 订阅者读取静态变换。
    _broadcaster = publish_mount(config, frame_id)
    bridge = CvBridge()
    while not rospy.is_shutdown():
        with open_camera(**settings) as cap:
            rate = rospy.Rate(fps)
            first_frame = True
            while cap.isOpened() and not rospy.is_shutdown():
                try:
                    ok, frame = cap.read()
                except cv2.error as exc:
                    rospy.logwarn_throttle(5, "Camera read failed: %s", exc)
                    break
                stamp = rospy.Time.now()  # OpenCV 无硬件时戳，采用 read 返回时刻
                if not ok or frame is None or not frame.size:
                    break
                h, w = frame.shape[:2]
                if info.K[0] and (w, h) != (info.width, info.height):
                    raise ValueError("Captured image %dx%d does not match calibration %dx%d" %
                                     (w, h, info.width, info.height))
                if first_frame:
                    if (w, h) != (width, height):
                        rospy.logwarn("Requested %dx%d, received %dx%d", width, height, w, h)
                    rospy.loginfo("First frame %dx%d, publishing at up to %.2f Hz", w, h, fps)
                    first_frame = False
                info.width, info.height = w, h
                try:
                    image = bridge.cv2_to_imgmsg(frame, encoding="bgr8")
                    image.header.stamp = stamp
                    image.header.frame_id = frame_id
                    info.header = image.header
                    info_pub.publish(info)
                    pub.publish(image)
                    if rect_pub is not None and rect_pub.get_num_connections():
                        rect = cv2.remap(frame, *maps, interpolation=cv2.INTER_LINEAR)
                        corrected = bridge.cv2_to_imgmsg(rect, encoding="bgr8")
                        corrected.header = image.header
                        rect_pub.publish(corrected)
                except CvBridgeError as exc:
                    rospy.logerr_throttle(2, "Image conversion failed: %s", exc)
                rate.sleep()
        if not rospy.is_shutdown():
            rospy.logwarn_throttle(5, "Camera %s unavailable, reconnecting", settings["device"])
            time.sleep(1)


if __name__ == "__main__":
    try:
        main()
    except (ValueError, TypeError, KeyError, OSError, yaml.YAMLError, cv2.error) as exc:
        rospy.logfatal("Camera configuration failed: %s", exc)
        raise SystemExit(1)
