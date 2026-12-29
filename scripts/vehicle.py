"""Create a machine-local hardware profile or validate it before opening devices."""
import argparse
import json
import math
from pathlib import Path
import shutil
import sys

import yaml

ROOT = Path(__file__).resolve().parents[1]
# Profile creation also works before catkin_make and without a running ROS graph.
sys.path.insert(0, str(ROOT / "src/uav_bringup/src"))
from uav_bringup.profile import flight_connection

# The SDK's JSON keys and the ROS file names use different capitalization.
MODELS = {"mid360": "MID360", "mid360s": "MID360s", "mid360l": "MID360l"}
SDK_KEYS = {"mid360": "MID360", "mid360s": "Mid360s", "mid360l": "Mid360l"}


def initialize_camera(directory):
    """Add an independent camera profile without inheriting measured values."""
    if not (directory / "vehicle.yaml").is_file():
        raise ValueError("请指定已有机体目录，缺少 vehicle.yaml")
    camera = directory / "camera"
    camera.mkdir(exist_ok=False)
    shutil.copyfile(ROOT / "config/vehicles/camera.yaml", camera / "camera.yaml")
    (camera / "extrinsics.yaml").write_text(
        "# camera_link 在 base_frame 中的位姿 [x, y, z, qx, qy, qz, qw]，平移单位米。\n"
        "# 留空时不发布相机 TF。请填写本机实测值。\n"
        "mount_xyz_q: []\n", encoding="utf-8")


def initialize_servo(directory):
    """Add the optional board without changing an existing airframe or device profile."""
    if not (directory / "vehicle.yaml").is_file():
        raise ValueError("请指定已有机体目录，缺少 vehicle.yaml")
    data = (ROOT / "config/vehicles/servo.yaml").read_bytes()
    servo = directory / "servo"
    servo.mkdir(exist_ok=False)
    with (servo / "servo.yaml").open("xb") as output:
        output.write(data)


def initialize(directory, model):
    directory.mkdir(parents=True, exist_ok=False)
    (directory / "vehicle.yaml").write_text(yaml.safe_dump({
        "model": model, "fcu_url": "/dev/ttyACM0:921600", "calibration_date": ""}))
    for name, template in {
        "lidar.json": "livox_ros_driver2/config/" + MODELS[model] + "_config.json",
        "calibration.yaml": "LiDAR_IMU_Init/config/mid360_O.yaml",
        "mavros.yaml": "VIO/resource/px4_config.yaml",
        "control.yaml": "uav_ctrl/config/uav_ctrl.yaml",
    }.items():
        if name == "control.yaml" and not (ROOT / "src" / template).exists():
            continue
        shutil.copyfile(ROOT / "src" / template, directory / name)
    mavros = directory / "mavros.yaml"
    if "target_system_id" not in read_yaml(mavros):
        mavros.write_text("# 按本机 PX4 的 MAV_SYS_ID 填写，机号不会自动写入飞控。\ntarget_system_id: 1\n"
                          + mavros.read_text())
    # A new vehicle must not silently inherit another airframe's calibration.
    mapping = yaml.safe_load((ROOT / "src/FAST_LIO/config/mid360.yaml").read_text())
    mapping["common"]["time_offset_lidar_to_imu"] = None
    mapping["mapping"].update(extrinsic_R=[], extrinsic_T=[])
    (directory / "mapping.yaml").write_text(yaml.safe_dump(mapping, sort_keys=False))
    initialize_camera(directory)
    initialize_servo(directory)


def read_yaml(path):
    data = yaml.safe_load(path.read_text())
    if not isinstance(data, dict):
        raise ValueError("需要 YAML 字典 " + str(path))
    return data


def check(directory, mode, model=None, *, with_system_id=False):
    config = read_yaml(directory / "vehicle.yaml")
    actual = config["model"]
    if actual not in MODELS or (model and model != actual):
        raise ValueError("雷达型号与机体配置不一致")
    net = json.loads((directory / "lidar.json").read_text())
    key = SDK_KEYS[actual]
    if (not isinstance(net, dict) or set(SDK_KEYS.values()).intersection(net) != {key}
            or not isinstance(net[key], dict) or not net.get("lidar_configs")):
        raise ValueError("lidar.json 与雷达型号不匹配或没有设备")
    link = flight_connection(config, read_yaml(directory / "mavros.yaml"))
    if mode == "calib":
        read_yaml(directory / "calibration.yaml")
    else:
        cfg = read_yaml(directory / "mapping.yaml")
        r, t = cfg["mapping"]["extrinsic_R"], cfg["mapping"]["extrinsic_T"]
        dt = cfg["common"]["time_offset_lidar_to_imu"]
        if (not isinstance(r, list) or len(r) != 9 or not isinstance(t, list) or len(t) != 3
                or not all(type(v) in (int, float) and math.isfinite(v) for v in r + t + [dt])):
            raise ValueError("请先填写本机 mapping.yaml 的旋转、平移与时间偏移")
        if not config.get("calibration_date"):
            print("[WARN] 机体档案尚未记录标定日期", file=sys.stderr)
        if mode == "platform" and (directory / "control.yaml").exists():
            read_yaml(directory / "control.yaml")
    settings = (actual, link["fcu_url"])
    return settings + (link["target_system_id"],) if with_system_id else settings


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("action", choices=("init", "init-camera", "init-servo", "servo", "lio", "calib", "platform"))
    parser.add_argument("directory", type=Path)
    parser.add_argument("--model", choices=MODELS)
    parser.add_argument("--with-system-id", action="store_true", help="在型号和串口后输出 MAVROS 目标系统 ID")
    args = parser.parse_args()
    if args.action == "init":
        if not args.model:
            parser.error("init requires --model")
        initialize(args.directory, args.model)
    elif args.action == "init-camera":
        initialize_camera(args.directory)
    elif args.action == "init-servo":
        initialize_servo(args.directory)
    elif args.action == "servo":
        sys.path.insert(0, str(ROOT / "src/uav_servo/src"))
        from uav_servo.configuration import load_servo_config
        servo = load_servo_config(args.directory)
        print("舵机配置检查通过", servo["port"], servo["baud"], "channel", servo["channel"])
    else:
        print(*check(args.directory, args.action, args.model, with_system_id=args.with_system_id), sep="\n")


if __name__ == "__main__":
    try:
        main()
    except (KeyError, ValueError, TypeError, OSError, yaml.YAMLError) as exc:
        sys.exit("[ERROR] 机体配置 " + str(exc))
