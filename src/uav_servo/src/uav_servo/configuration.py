"""Read a base airframe's servo profile without opening the serial port or importing ROS."""
from pathlib import Path
import re

import yaml


def validate_servo(config, *, simulated=False):
    """Validate only serial transport. Each task owns mechanisms and timings."""
    if not isinstance(config, dict) or set(config) != {"port", "baud"}:
        raise ValueError("servo.yaml 只允许 port 和 baud，请将机构和时序参数迁至上层任务配置")
    port = config["port"]
    if simulated:
        if port != "simulated":
            raise ValueError("仿真舵机端口应为 simulated")
    elif (not isinstance(port, str) or not re.fullmatch(r"/dev/[a-zA-Z0-9_./+:-]+", port)
          or ".." in Path(port).parts):
        raise ValueError("servo.port 需要本机 /dev/ 下的串口")
    baud = config["baud"]
    if type(baud) is not int or not 1200 <= baud <= 2000000:
        raise ValueError("servo.baud 需要 1200 到 2000000 之间的整数")
    return config


def load_servo_config(vehicle):
    path = Path(vehicle).expanduser() / "servo" / "servo.yaml"
    if not path.is_file():
        raise ValueError("缺少 %s，请在底座执行 python3 scripts/vehicle.py init-servo %s" % (path, path.parent.parent))
    try:
        # Duplicate keys must not silently select a different serial device.
        source = path.read_text(encoding="utf-8")
        node = yaml.compose(source, Loader=yaml.SafeLoader)
        if not isinstance(node, yaml.MappingNode) or len(set(k.value for k, _ in node.value)) != len(node.value):
            raise ValueError("舵机配置需为无重复键的字典")
        return validate_servo(yaml.safe_load(source))
    except (ValueError, TypeError, yaml.YAMLError) as exc:
        raise ValueError("%s: %s" % (path, exc)) from exc
