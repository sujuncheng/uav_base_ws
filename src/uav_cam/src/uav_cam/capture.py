"""Shared V4L2 negotiation and exposure handling for publishing and calibration."""
import logging
import math
import sys
from contextlib import contextmanager

import cv2
try:
    import rospy
except ModuleNotFoundError as exc:
    if exc.name != "rospy":
        raise
    rospy = None  # USB-only inspection tools do not require a ROS environment.

from .configuration import capture_options, parse_device  # re-export for existing callers


def _info(*args):
    (rospy.loginfo if rospy else logging.info)(*args)


def _warn(*args):
    (rospy.logwarn if rospy else logging.warning)(*args)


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
        _info("Fixed exposure %.1f ms", ticks / 10)
        yield
    finally:
        for prop, previous in ((cv2.CAP_PROP_EXPOSURE, value), (cv2.CAP_PROP_AUTO_EXPOSURE, mode)):
            try:
                if cap.set(prop, previous):
                    continue
            except cv2.error:
                pass  # 设备可能已拔出，仍尝试恢复另一项。
            _warn("Could not restore camera property %s", prop)


@contextmanager
def open_camera(device, width, height, capture_fps, fourcc, exposure_ms, buffer_size=2):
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
        if v4l2 and not cap.set(cv2.CAP_PROP_BUFFERSIZE, buffer_size):
            _warn("Camera %s kept its default buffer count", device)
        # 改变分辨率或缓冲数可能重置设备，最后设置帧率并读回协商结果。
        accepted = cap.set(cv2.CAP_PROP_FPS, capture_fps)
        if not cap.isOpened():
            yield cap
            return
        actual_format = fourcc_name(cap.get(cv2.CAP_PROP_FOURCC))
        actual_fps = cap.get(cv2.CAP_PROP_FPS)
        if v4l2 and fourcc and actual_format != fourcc:
            _warn("Camera %s requested %s, driver selected %s", device, fourcc, actual_format)
        if v4l2 and (not accepted or not math.isclose(actual_fps, capture_fps, rel_tol=0.01)):
            _warn("Camera %s requested %.2f fps, driver reports %.2f fps", device, capture_fps, actual_fps)

        with camera_exposure(cap, exposure_ms):
            _info("Camera %s opened via %s, %s, driver %.2f fps",
                  device, cap.getBackendName(), actual_format, actual_fps)
            yield cap
    finally:
        cap.release()
