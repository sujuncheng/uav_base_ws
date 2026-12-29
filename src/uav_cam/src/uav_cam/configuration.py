"""Paths are relative to the selected camera.yaml, never to another airframe."""
import math
from pathlib import Path

import yaml


def read_yaml(path):
    with Path(path).expanduser().open(encoding="utf-8") as stream:
        data = yaml.safe_load(stream)
    if not isinstance(data, dict):
        raise ValueError("Expected a YAML mapping in %s" % path)
    return data


def load_camera_config(path):
    """Read a camera profile with its origin, for ROS-free consumers."""
    source = Path(path).expanduser().absolute()
    return dict(read_yaml(source), config_file=str(source))


def read_intrinsics(path):
    """Read the same raw camera fields used by CameraInfo, without importing ROS."""
    cfg = read_yaml(path)
    fields = dict(width=cfg["image_width"], height=cfg["image_height"],
                  distortion_model=cfg["distortion_model"])
    for field, key, size in (("K", "camera_matrix", 9), ("R", "rectification_matrix", 9),
                             ("P", "projection_matrix", 12), ("D", "distortion_coefficients", None)):
        values = cfg[key]["data"]
        if (not isinstance(values, list) or (size and len(values) != size)
                or not all(type(v) in (float, int) and math.isfinite(v) for v in values)):
            raise ValueError("Invalid calibration field " + key)
        fields[field] = list(map(float, values))
    if (any(type(fields[k]) is not int or fields[k] <= 0 for k in ("width", "height"))
            or min(fields["K"][0], fields["K"][4]) <= 0):
        raise ValueError("Invalid resolution or focal length")
    return fields


def camera_file(config, key, default_name, for_write=False):
    """Only 'auto' tolerates a missing file. Explicit paths must load successfully."""
    setting = config.get(key, "auto")
    if not setting:
        return None
    automatic = setting == "auto"
    source = config.get("config_file")
    if automatic and not source:
        return None
    path = Path(default_name if automatic else setting).expanduser()
    if source and not path.is_absolute():
        path = Path(source).expanduser().parent / path
    if automatic and not for_write and not path.exists():
        return None
    return path


def mount_pose(config):
    """Return camera_link pose in base_frame, or None when no TF is requested."""
    if not config.get("publish_tf", True):
        return None
    values = config.get("mount_xyz_q")
    if values is None:
        path = camera_file(config, "extrinsics_file", "extrinsics.yaml")
        if not path:
            return None
        values = read_yaml(path)["mount_xyz_q"]
    if isinstance(values, str):
        values = values.split()
    if values == []:
        return None
    if not isinstance(values, list) or len(values) != 7:
        raise ValueError("mount_xyz_q requires x y z qx qy qz qw")
    pose = list(map(float, values))
    norm = math.sqrt(sum(v * v for v in pose[3:]))
    if not all(map(math.isfinite, pose)) or not math.isclose(norm, 1.0, abs_tol=1e-3):
        raise ValueError("mount_xyz_q requires finite values and a unit quaternion")
    return pose[:3] + [v / norm for v in pose[3:]]


def capture_options(config):
    """Use identical sensor settings during calibration and normal operation."""
    device = parse_device(config.get("device_id", 0))
    if not ((type(device) is int and device >= 0) or (isinstance(device, str) and device.strip())):
        raise ValueError("device_id must be a non-negative index or a device path")
    width, height = int(config.get("width", 640)), int(config.get("height", 480))
    capture_fps = float(config.get("capture_fps", config.get("fps", 30)))
    fourcc = config.get("fourcc", "MJPG")
    buffer_size = int(config.get("buffer_size", 2))
    exposure_ms = float(config.get("exposure_ms", 0))
    if min(width, height, buffer_size) <= 0 or not math.isfinite(capture_fps) or capture_fps <= 0:
        raise ValueError("Invalid capture settings")
    if not isinstance(fourcc, str) or (fourcc and (len(fourcc) != 4 or not fourcc.isascii())):
        raise ValueError("fourcc must be empty or four ASCII characters")
    if not math.isfinite(exposure_ms) or (exposure_ms != 0 and exposure_ms < 0.1):
        raise ValueError("exposure_ms must be 0 or at least 0.1 ms")
    return dict(device=device, width=width, height=height, capture_fps=capture_fps,
                fourcc=fourcc.upper(), exposure_ms=exposure_ms, buffer_size=buffer_size)


def parse_device(device_param):
    """兼容整数索引（如 0）和设备路径（如 /dev/video0）."""
    if isinstance(device_param, int):
        return device_param
    if isinstance(device_param, str) and device_param.isdigit():
        return int(device_param)
    return device_param
