"""Read a base airframe's servo profile without opening the serial port or importing ROS."""
import math
from pathlib import Path
import re

import yaml


def _integer(value, key, low, high):
    if type(value) is not int or not low <= value <= high:
        raise ValueError("servo.%s 需要 %d 到 %d 之间的整数" % (key, low, high))


def validate_servo(config, *, simulated=False):
    keys = {"port", "baud", "position_flu_m", "channel", "idle_deg",
            "closed_deg", "open_deg", "ack_timeout_s"}
    if not isinstance(config, dict) or set(config) != keys:
        raise ValueError("舵机配置缺项或多余字段，请核对 servo.yaml 模板")
    port = config["port"]
    if simulated:
        if port != "simulated":
            raise ValueError("仿真舵机端口应为 simulated")
    elif (not isinstance(port, str) or not re.fullmatch(r"/dev/[a-zA-Z0-9_./+:-]+", port)
          or ".." in Path(port).parts):
        raise ValueError("servo.port 需要本机 /dev/ 下的串口")
    _integer(config["baud"], "baud", 1200, 2000000)
    mount = config["position_flu_m"]
    if (not isinstance(mount, list) or len(mount) != 3 or
            not all(type(v) in (int, float) and math.isfinite(v) and abs(v) <= 2 for v in mount)):
        raise ValueError("请填写 servo.position_flu_m 三轴实测偏移，单位米")
    idle = config["idle_deg"]
    if not isinstance(idle, list) or len(idle) not in (3, 6):
        raise ValueError("servo.idle_deg 须与固件的 3 或 6 个通道一致")
    _integer(config["channel"], "channel", 0, len(idle)-1)
    for angle in idle:
        _integer(angle, "idle_deg", 0, 180)
    for key in ("closed_deg", "open_deg"):
        _integer(config[key], key, 0, 180)
    if config["closed_deg"] == config["open_deg"]:
        raise ValueError("servo.closed_deg 与 servo.open_deg 不能相同")
    timeout = config["ack_timeout_s"]
    if type(timeout) not in (int, float) or not .1 <= timeout <= 5.:
        raise ValueError("servo.ack_timeout_s 超出 0.1 到 5 秒范围")
    return config


def load_servo_config(vehicle):
    path = Path(vehicle).expanduser() / "servo" / "servo.yaml"
    if not path.is_file():
        raise ValueError("缺少 %s，请在底座执行 python3 scripts/vehicle.py init-servo %s" % (path, path.parent.parent))
    try:
        # Duplicate keys would silently select the last channel or serial port.
        source = path.read_text(encoding="utf-8")
        node = yaml.compose(source, Loader=yaml.SafeLoader)
        if not isinstance(node, yaml.MappingNode) or len(set(k.value for k, _ in node.value)) != len(node.value):
            raise ValueError("舵机配置需为无重复键的字典")
        return validate_servo(yaml.safe_load(source))
    except (ValueError, TypeError, yaml.YAMLError) as exc:
        raise ValueError("%s: %s" % (path, exc)) from exc
