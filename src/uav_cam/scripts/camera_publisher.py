#!/usr/bin/env python3
"""参数化 USB/OpenCV 相机图像发布节点（支持无图形化 SSH 环境）."""

import cv2
import rospy
from cv_bridge import CvBridge, CvBridgeError
from sensor_msgs.msg import Image


def parse_device(device_param):
    """兼容整数索引（如 0）和设备路径（如 /dev/video0）."""
    if isinstance(device_param, int):
        return device_param
    if isinstance(device_param, str) and device_param.isdigit():
        return int(device_param)
    return device_param


def main():
    rospy.init_node("uav_cam_node")

    device_param = rospy.get_param("~device_id", 0)
    image_topic = rospy.get_param("~image_topic", "/usb_cam/image_raw")
    frame_id = rospy.get_param("~frame_id", "camera_link")
    width = int(rospy.get_param("~width", 640))
    height = int(rospy.get_param("~height", 480))
    fps = float(rospy.get_param("~fps", 30.0))

    device = parse_device(device_param)
    cap = cv2.VideoCapture(device)
    if not cap.isOpened():
        rospy.logerr("Cannot open camera device: %s", str(device))
        return

    cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
    cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
    cap.set(cv2.CAP_PROP_FPS, fps)

    pub = rospy.Publisher(image_topic, Image, queue_size=5)
    bridge = CvBridge()
    rate = rospy.Rate(fps if fps > 0 else 30.0)

    rospy.loginfo(
        "uav_cam started: device=%s -> topic=%s (%dx%d @ %.1f Hz)",
        str(device), image_topic, width, height, fps
    )

    try:
        while not rospy.is_shutdown():
            ret, frame = cap.read()
            if not ret:
                rospy.logwarn_throttle(2.0, "Failed to capture frame from camera: %s", str(device))
                rate.sleep()
                continue

            try:
                msg = bridge.cv2_to_imgmsg(frame, encoding="bgr8")
                msg.header.stamp = rospy.Time.now()
                msg.header.frame_id = frame_id
                pub.publish(msg)
            except CvBridgeError as exc:
                rospy.logerr_throttle(2.0, "CvBridge error: %s", str(exc))

            rate.sleep()
    finally:
        cap.release()


if __name__ == "__main__":
    main()
