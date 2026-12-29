"""Keep ROS launch arguments and per-vehicle MAVROS settings consistent."""


def flight_connection(vehicle, mavros):
    """Resolve an existing airframe. Older unnumbered profiles use the launch default (1)."""
    url = vehicle.get("fcu_url")
    if not isinstance(url, str) or not url.strip() or any(c.isspace() for c in url):
        raise ValueError("vehicle.yaml 的 fcu_url 无效")
    if "fcu_url" in mavros and mavros["fcu_url"] != url:
        raise ValueError("mavros.yaml 与 vehicle.yaml 的 fcu_url 冲突，串口请统一在 vehicle.yaml 设置")
    system = mavros.get("target_system_id", vehicle.get("target_system_id", 1))
    if type(system) is not int or not 1 <= system <= 255:
        raise ValueError("target_system_id 需要 1 到 255 之间的整数")
    if "target_system_id" in vehicle and (type(vehicle["target_system_id"]) is not int
                                          or vehicle["target_system_id"] != system):
        raise ValueError("底座两处 target_system_id 冲突，请统一在 mavros.yaml 设置")
    return {"fcu_url": url, "target_system_id": system}
