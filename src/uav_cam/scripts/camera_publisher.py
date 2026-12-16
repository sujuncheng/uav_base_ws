#!/usr/bin/env python3
"""参数化 USB/OpenCV 相机图像发布节点（支持无图形化 SSH 环境）."""

import math
import os
import time

import cv2
import yaml
import rospy
from cv_bridge import CvBridge, CvBridgeError
from sensor_msgs.msg import CameraInfo, Image


def parse_device(device_param):
    """兼容整数索引（如 0）和设备路径（如 /dev/video0）."""
    if isinstance(device_param, int):
        return device_param
    if isinstance(device_param, str) and device_param.isdigit():
        return int(device_param)
    return device_param


def load_info(path):
    info = CameraInfo()
    if not path:
        return info  # K[0] == 0 表示未标定，不能使用该图像计算量测位置
    with open(os.path.expanduser(path), encoding="utf8") as stream:
        cfg = yaml.safe_load(stream)
    info.width = int(cfg["image_width"])
    info.height = int(cfg["image_height"])
    info.distortion_model = cfg["distortion_model"]
    for field, key, size in (("K", "camera_matrix", 9), ("R", "rectification_matrix", 9),
                             ("P", "projection_matrix", 12), ("D", "distortion_coefficients", None)):
        values = list(map(float, cfg[key]["data"]))
        if (size and len(values) != size) or not all(map(math.isfinite, values)):
            raise ValueError("Invalid calibration field " + key)
        setattr(info, field, values)
    if min(info.width, info.height, info.K[0], info.K[4]) <= 0:
        raise ValueError("Invalid resolution or focal length")
    return info


def main():
    rospy.init_node("uav_cam_node")
    device = parse_device(rospy.get_param("~device_id", 0))
    frame_id = rospy.get_param("~frame_id", "camera_optical_frame")
    width = int(rospy.get_param("~width", 640))
    height = int(rospy.get_param("~height", 480))
    fps = float(rospy.get_param("~fps", 30.0))
    if not math.isfinite(fps) or min(width, height, fps) <= 0:
        raise ValueError("Invalid capture settings")
    info = load_info(rospy.get_param("~calibration_file", ""))
    if not info.K[0]:
        rospy.logwarn("No calibration supplied. CameraInfo reports an uncalibrated camera.")
    pub = rospy.Publisher(rospy.get_param("~image_topic", "/usb_cam/image_raw"), Image, queue_size=1)
    info_pub = rospy.Publisher(rospy.get_param("~info_topic", "/usb_cam/camera_info"), CameraInfo, queue_size=1)
    bridge = CvBridge()
    rate = rospy.Rate(fps)
    while not rospy.is_shutdown():
        cap = cv2.VideoCapture(device)
        try:
            if cap.isOpened():
                cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
                cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
                cap.set(cv2.CAP_PROP_FPS, fps)
                cap.set(cv2.CAP_PROP_BUFFERSIZE, 1)
            while cap.isOpened() and not rospy.is_shutdown():
                ok, frame = cap.read()
                stamp = rospy.Time.now()  # OpenCV 无硬件时戳，采用 read 返回时刻
                if not ok:
                    break
                h, w = frame.shape[:2]
                if info.K[0] and (w, h) != (info.width, info.height):
                    raise ValueError("Captured image resolution does not match calibration")
                info.width, info.height = w, h
                try:
                    image = bridge.cv2_to_imgmsg(frame, encoding="bgr8")
                    image.header.stamp = stamp
                    image.header.frame_id = frame_id
                    info.header = image.header
                    info_pub.publish(info)
                    pub.publish(image)
                except CvBridgeError as exc:
                    rospy.logerr_throttle(2, "Image conversion failed: %s", exc)
                rate.sleep()
        finally:
            cap.release()
        if not rospy.is_shutdown():
            rospy.logwarn_throttle(5, "Camera %s unavailable, reconnecting", device)
            time.sleep(1)


if __name__ == "__main__":
    main()
