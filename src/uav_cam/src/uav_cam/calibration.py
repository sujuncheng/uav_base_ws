"""Monocular chessboard calibration. No ROS master or camera is needed offline."""
import math

import cv2
import numpy as np


def find_corners(gray, pattern):
    """Locate at preview resolution, then refine on the original pixels."""
    scale = min(1.0, 1280.0 / max(gray.shape))
    small = cv2.resize(gray, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA) if scale < 1 else gray
    flags = cv2.CALIB_CB_ADAPTIVE_THRESH | cv2.CALIB_CB_NORMALIZE_IMAGE | cv2.CALIB_CB_FAST_CHECK
    found, corners = cv2.findChessboardCorners(small, pattern, flags)
    if not found:
        return None
    if scale < 1:
        corners = (corners + 0.5) / scale - 0.5
    return cv2.cornerSubPix(gray, corners, (5, 5), (-1, -1),
                            (cv2.TERM_CRITERIA_EPS | cv2.TERM_CRITERIA_COUNT, 30, 0.01))


def corner_shift(first, current):
    """RMS displacement in pixels, accounting for a reversal of corner order."""
    return math.sqrt(min(np.mean(np.sum((first - ordered) ** 2, axis=2))
                         for ordered in (current, current[::-1])))


def new_view(corners, views, size):
    threshold = 0.03 * math.hypot(*size)
    return all(corner_shift(previous, corners) >= threshold for previous in views)


class SteadyBoard:
    """Use a fixed reference so even small frame-to-frame motion accumulates."""
    def __init__(self, size):
        self.hold_seconds = 0.6
        self.max_shift_px = max(2.0, 4.0 * max(size) / 1920)
        self.reset()

    def reset(self):
        self.anchor = None
        self.count = 0
        self.progress = 0.0

    def update(self, corners, now):
        if corners is None:
            self.reset()
            return False
        if (self.anchor is None or now - self.last_seen > 0.5
                or corner_shift(self.anchor, corners) > self.max_shift_px):
            self.anchor = corners.copy()
            self.since = now
            self.count = 0
        self.last_seen = now
        self.count += 1
        self.progress = min(1.0, (now - self.since) / self.hold_seconds, self.count / 4)
        return self.progress >= 1.0


class CoverageError(ValueError):
    """Additional views can improve board coverage."""


class ReprojectionError(ValueError):
    """Keep per-view residuals so the caller can request a replacement."""
    def __init__(self, rms, limit, errors):
        super().__init__("重投影 RMS %.3f px 超出要求 %.3f px" % (rms, limit))
        self.rms = rms
        self.errors = errors
        self.worst = int(np.argmax(errors))


def check_coverage(views, pattern, size):
    """A flat board translated parallel to the sensor does not constrain focal length."""
    spans = np.ptp(np.concatenate(views).reshape(-1, 2), axis=0) / size
    if min(spans) < 0.5:
        raise CoverageError("角点分布过于集中，请让棋盘覆盖画面中心、四边和四角")
    for view in views:
        grid = view.reshape(pattern[1], pattern[0], 2)
        tl, tr, bl, br = grid[0, 0], grid[0, -1], grid[-1, 0], grid[-1, -1]
        for a, b in ((tr - tl, br - bl), (bl - tl, br - tr)):
            lengths = np.linalg.norm([a, b], axis=1)
            if max(lengths) > 1.05 * min(lengths):
                return
    raise CoverageError("棋盘缺少透视变化，请分别绕水平轴和竖直轴倾斜采集")


def matrix(values):
    return {"rows": values.shape[0], "cols": values.shape[1], "data": values.ravel().tolist()}


def calibrate(views, pattern, square_mm, size, max_rms_px):
    """Fit the five-coefficient pinhole model and return ROS CameraInfo YAML data."""
    if len(views) < 10:
        raise ValueError("至少需要 10 个不同视角")
    check_coverage(views, pattern, size)
    grid = np.zeros((pattern[0] * pattern[1], 3), np.float32)
    grid[:, :2] = np.mgrid[:pattern[0], :pattern[1]].T.reshape(-1, 2) * (square_mm / 1000.0)
    rms, k, d, _, _, _, _, per_view = cv2.calibrateCameraExtended(
        [grid] * len(views), views, size, None, None)
    errors = per_view.ravel().tolist()
    if not math.isfinite(rms) or len(errors) != len(views) or not all(map(math.isfinite, errors)):
        raise ValueError("无法得到有效的重投影误差，请检查角点和视角分布")
    if rms > max_rms_px:
        raise ReprojectionError(rms, max_rms_px, errors)
    if (not np.isfinite(k).all() or not np.isfinite(d).all() or min(k[0, 0], k[1, 1]) <= 0
            or not 0 < k[0, 2] < size[0] or not 0 < k[1, 2] < size[1]):
        raise ValueError("内参异常，请增大棋盘的覆盖范围和倾斜角度后重新标定")
    # 单目矫正使用原焦距、主点和输出尺寸。R 与机体安装外参无关。
    return {
        "image_width": size[0], "image_height": size[1], "camera_name": "uav_cam",
        "camera_matrix": matrix(k), "distortion_model": "plumb_bob",
        "distortion_coefficients": matrix(d.reshape(1, -1)),
        "rectification_matrix": matrix(np.eye(3)),
        "projection_matrix": matrix(np.column_stack((k, np.zeros(3)))),
        "calibration": {"columns": pattern[0], "rows": pattern[1], "square_mm": square_mm,
                        "samples": len(views), "rms_px": float(rms), "per_view_rms_px": errors},
    }
