"""Integrated physical entry point with synthetic scans and no device launchers."""
import os
from pathlib import Path
import shutil
import signal
import subprocess
import time

import rospy
from livox_ros_driver2.msg import CustomMsg
from sensor_msgs.msg import Imu

from offline import scan


def run_platform(run, wait_for, phase, goals, outputs, requested):
    # The caller has verified the isolated network namespace. Only the bridge,
    # FAST-LIO and controller may be launched for real.
    root = Path(os.environ["ROS_HOME"]) / "platform"
    (root / "devel").mkdir(parents=True)
    (root / "bin").mkdir()
    shutil.copy("start_physical.sh", root)
    shutil.copytree("scripts", root / "scripts")
    shutil.copytree("src/uav_ctrl/config", root / "src/uav_ctrl/config")
    os.environ["REAL_ROSLAUNCH"] = shutil.which("roslaunch")
    (root / "devel/setup.bash").write_text('export PATH="$PWD/bin:$PATH" UAV_DATA_DIR="$PWD/data"\n')
    stubs = {
        "rosservice": 'echo /mavros/set_message_interval; echo "success: True"',
        "roslaunch": """
case "$*" in
    *communication.launch*) echo "$$" > comm.pid; exec sleep 90 ;;
    *livox_ros_driver2*) exec sleep 90 ;;
    *localization.launch*|*"uav_ctrl ctrl.launch"*) exec "$REAL_ROSLAUNCH" "$@" ;;
    *) exit 2 ;;
esac
"""}
    for name, script in stubs.items():
        path = root / "bin" / name
        path.write_text("#!/bin/bash\n" + script + "\n")
        path.chmod(0o755)

    lidar = rospy.Publisher("/livox/lidar", CustomMsg, queue_size=5)
    imu = rospy.Publisher("/mavros/imu/data_raw", Imu, queue_size=50)
    cloud = scan()
    motion = Imu()
    motion.linear_acceleration.z = 9.81
    platform = run("bash", str(root / "start_physical.sh"), "--fcu", "fixture")
    start = time.time()
    for i in range(200):
        assert platform.poll() is None
        stamp = start + i * 0.1
        for k in range(15):
            t = stamp + k / 150
            time.sleep(max(0, t - time.time()))
            motion.header.stamp = rospy.Time.from_sec(t)
            imu.publish(motion)
        cloud.header.stamp = rospy.Time.from_sec(stamp)
        cloud.timebase = cloud.header.stamp.to_nsec()
        lidar.publish(cloud)
        if phase() == "HOVER":
            break
    assert phase() == "HOVER" and outputs and not goals and not requested
    subprocess.run(["rosnode", "kill", "/px4_realsense_bridge_node"], check=True, timeout=4)
    wait_for(lambda: requested and phase() in ("LANDING", "LAND_FAILED"))
    wait_for(lambda: not lidar.get_num_connections(), 9)
    assert platform.poll() is None and not goals
    os.kill(int((root / "comm.pid").read_text()), 0)
    subprocess.run(["rosnode", "kill", "/uav_ctrl_node"], check=True, timeout=4)
    wait_for(lambda: subprocess.call(["pgrep", "-x", "uav_ctrl_node"], stdout=subprocess.DEVNULL) == 1)
    platform.send_signal(signal.SIGTERM)
    assert platform.wait(timeout=6) == 143
