"""Check the selected ROS graph before running a demo against an existing controller."""
import os
import sys
from urllib.parse import urlsplit

from rosgraph import Master


def verify(target, master, uri):
    if target not in ("--sim", "--physical"):
        raise ValueError("请指定 --sim 或 --physical")
    sim = target == "--sim"
    if sim != (urlsplit(uri).port == 11321):
        raise ValueError("仿真专用端口 11321 与所选环境不符")
    clock = master.getParam("/use_sim_time") if master.hasParam("/use_sim_time") else False
    role = master.getParam("/uav_ctrl_node/if_physical")
    if clock is not sim or not isinstance(role, bool) or role == sim:
        raise ValueError("时钟、控制器模式与指定环境不符")


if __name__ == "__main__":
    address = os.environ.get("ROS_MASTER_URI", "http://localhost:11311")
    try:
        verify(sys.argv[1], Master("/demo_target_check"), address)
    except Exception as exc:
        sys.exit("[ERROR] 无法确认目标平台 %s (%s)" % (address, exc))
    print("[INFO] 已确认目标平台", sys.argv[1], address)
