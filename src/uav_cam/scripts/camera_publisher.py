#!/usr/bin/env python3
"""参数化 USB/OpenCV 相机图像发布节点（支持无图形化 SSH 环境）."""

import math
import os
import sys
import time
from contextlib import contextmanager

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


def fourcc_name(value):
    code = int(value) if math.isfinite(value) else 0
    if not 0 < code <= 0xffffffff:
        return "unknown"
    name = code.to_bytes(4, "little").decode("ascii", errors="replace")
    return name if name.isprintable() else "unknown"


@contextmanager
def camera_exposure(cap, exposure_ms):
    """仅显式指定曝光时切换为手动，释放相机前还原原值和模式。"""
    if not exposure_ms:
        yield
        return

    # V4L2_EXPOSURE_MANUAL = 1，EXPOSURE_ABSOLUTE 的单位为 100 微秒。
    mode = cap.get(cv2.CAP_PROP_AUTO_EXPOSURE)
    value = cap.get(cv2.CAP_PROP_EXPOSURE)
    if mode not in (0, 1, 2, 3) or not math.isfinite(value) or value <= 0:
        raise ValueError("Camera exposure controls are unavailable")
    if not cap.set(cv2.CAP_PROP_AUTO_EXPOSURE, 1):
        raise ValueError("Camera does not support manual exposure")
    try:
        ticks = round(exposure_ms * 10)
        if (cap.get(cv2.CAP_PROP_AUTO_EXPOSURE) != 1 or not cap.set(cv2.CAP_PROP_EXPOSURE, ticks)
                or cap.get(cv2.CAP_PROP_EXPOSURE) != ticks):
            raise ValueError("Camera rejected exposure_ms=%s" % exposure_ms)
        rospy.loginfo("Fixed exposure %.1f ms", ticks / 10)
        yield
    finally:
        for prop, previous in ((cv2.CAP_PROP_EXPOSURE, value), (cv2.CAP_PROP_AUTO_EXPOSURE, mode)):
            try:
                if cap.set(prop, previous):
                    continue
            except cv2.error:
                pass  # 设备可能已拔出，仍尝试恢复另一项。
            rospy.logwarn("Could not restore camera property %s", prop)


@contextmanager
def open_camera(device, width, height, capture_fps, fourcc, exposure_ms):
    # Linux 本地摄像头直接走 V4L2，文件、URL 和自定义管线仍由 OpenCV 选择后端。
    v4l2 = sys.platform.startswith("linux") and (
        isinstance(device, int) or str(device).startswith("/dev/"))
    if exposure_ms and not v4l2:
        raise ValueError("exposure_ms requires a local V4L2 camera")
    cap = cv2.VideoCapture(device, cv2.CAP_V4L2) if v4l2 else cv2.VideoCapture(device)
    try:
        if not cap.isOpened():
            yield cap
            return

        if v4l2 and fourcc:
            cap.set(cv2.CAP_PROP_FOURCC, cv2.VideoWriter_fourcc(*fourcc))
        cap.set(cv2.CAP_PROP_FRAME_WIDTH, width)
        cap.set(cv2.CAP_PROP_FRAME_HEIGHT, height)
        # 单缓冲会让 UVC 在解码和发布期间无处写入下一帧。ROS 发布队列仍为 1。
        if v4l2 and not cap.set(cv2.CAP_PROP_BUFFERSIZE, 2):
            rospy.logwarn("Camera %s kept its default buffer count", device)
        # 改变分辨率或缓冲数可能重置设备，最后设置帧率并读回协商结果。
        accepted = cap.set(cv2.CAP_PROP_FPS, capture_fps)
        if not cap.isOpened():
            yield cap
            return
        actual_format = fourcc_name(cap.get(cv2.CAP_PROP_FOURCC))
        actual_fps = cap.get(cv2.CAP_PROP_FPS)
        if v4l2 and fourcc and actual_format != fourcc:
            rospy.logwarn("Camera %s requested %s, driver selected %s", device, fourcc, actual_format)
        if v4l2 and (not accepted or not math.isclose(actual_fps, capture_fps, rel_tol=0.01)):
            rospy.logwarn("Camera %s requested %.2f fps, driver reports %.2f fps",
                          device, capture_fps, actual_fps)

        with camera_exposure(cap, exposure_ms):
            rospy.loginfo("Camera %s opened via %s, %s, driver %.2f fps",
                          device, cap.getBackendName(), actual_format, actual_fps)
            yield cap
    finally:
        cap.release()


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
    capture_fps = float(rospy.get_param("~capture_fps", fps))
    fourcc = rospy.get_param("~fourcc", "MJPG").upper()
    exposure_ms = float(rospy.get_param("~exposure_ms", 0))
    if not all(math.isfinite(v) and v > 0 for v in (width, height, fps, capture_fps)):
        raise ValueError("Invalid capture settings")
    if fourcc and (len(fourcc) != 4 or not fourcc.isascii()):
        raise ValueError("fourcc must be empty or four ASCII characters")
    if not math.isfinite(exposure_ms) or (exposure_ms != 0 and exposure_ms < 0.1):
        raise ValueError("exposure_ms must be 0 or at least 0.1 ms")
    info = load_info(rospy.get_param("~calibration_file", ""))
    if not info.K[0]:
        rospy.logwarn("No calibration supplied. CameraInfo reports an uncalibrated camera.")
    pub = rospy.Publisher(rospy.get_param("~image_topic", "/usb_cam/image_raw"), Image, queue_size=1)
    info_pub = rospy.Publisher(rospy.get_param("~info_topic", "/usb_cam/camera_info"), CameraInfo, queue_size=1)
    bridge = CvBridge()
    while not rospy.is_shutdown():
        with open_camera(device, width, height, capture_fps, fourcc, exposure_ms) as cap:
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
                    raise ValueError("Captured image resolution does not match calibration")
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
                except CvBridgeError as exc:
                    rospy.logerr_throttle(2, "Image conversion failed: %s", exc)
                rate.sleep()
        if not rospy.is_shutdown():
            rospy.logwarn_throttle(5, "Camera %s unavailable, reconnecting", device)
            time.sleep(1)


if __name__ == "__main__":
    main()
