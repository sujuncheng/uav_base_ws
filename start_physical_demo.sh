#!/bin/bash
# 实机模式启动 uav_ctrl 安全底座 + uav_demo 极简定点任务
# 前置条件：livox_ws 的 start_px4_LIO.sh 已启动并正常输出定位 (/mavros/local_position/pose 与 /Odometry)
# 用法:
#   bash start_physical_demo.sh                   # 默认 C++ 任务模板（实机安全模式，启动前预检定位流）
#   bash start_physical_demo.sh --py              # 使用 Python 版任务模板
#   bash start_physical_demo.sh --skip-odom-check # 跳过外部 /Odometry 预检（如改用纯光流/GPS 时）

set -u

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
cd "${SCRIPT_DIR}" || exit 1

DEMO_LAUNCH="waypoint_cpp.launch"
CHECK_EXT_ODOM="true"

usage() {
    echo "Usage: bash start_physical_demo.sh [--cpp|--py] [--skip-odom-check]"
}

for arg in "$@"; do
    case "$arg" in
        --py)              DEMO_LAUNCH="waypoint_py.launch" ;;
        --cpp)             DEMO_LAUNCH="waypoint_cpp.launch" ;;
        --skip-odom-check) CHECK_EXT_ODOM="false" ;;
        -h|--help)
            usage
            exit 0
            ;;
        *)
            echo "[ERROR] 未知参数: $arg"
            usage
            exit 1
            ;;
    esac
done

if [ ! -f "${SCRIPT_DIR}/devel/setup.bash" ]; then
    echo "[ERROR] 未找到 devel/setup.bash，请先在工作空间根目录执行 catkin_make。"
    exit 1
fi

# shellcheck disable=SC1091
set +u
source "${SCRIPT_DIR}/devel/setup.bash" --extend
set -u

# ---- 实机预检 1：防止重复启动 uav_ctrl ----
if pgrep -x "uav_ctrl_node" >/dev/null 2>&1; then
    echo "[ERROR] 检测到 uav_ctrl_node 已在运行，请先关闭后再启动。"
    exit 1
fi

# ---- 实机预检 2：校验 ROS Master 与定位数据流就绪 ----
if ! pgrep -x rosmaster >/dev/null 2>&1 && [[ "${ROS_MASTER_URI:-http://localhost:11311}" == *localhost* || "${ROS_MASTER_URI:-}" == *127.0.0.1* ]]; then
    echo "[ERROR] 未检测到运行中的 rosmaster，请先在另一终端启动 livox_ws (bash start_px4_LIO.sh)。"
    exit 1
fi

echo "[INFO] 正在预检底层定位话题 (/mavros/local_position/pose$( [ "${CHECK_EXT_ODOM}" = true ] && echo ' & /Odometry' ))..."
PYTHON_BIN="$(command -v python3 || command -v python || true)"
if [ -n "${PYTHON_BIN}" ]; then
    if ! CHECK_EXT_ODOM="${CHECK_EXT_ODOM}" "${PYTHON_BIN}" - <<'PYEOF'
import os
import sys
import time
import rospy
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry

check_odom = os.environ.get("CHECK_EXT_ODOM", "true") == "true"
rospy.init_node("uav_base_preflight_check", anonymous=True, disable_signals=True)
state = {"pose": 0, "odom": 0}

def pose_cb(_):
    state["pose"] += 1

def odom_cb(_):
    state["odom"] += 1

sub_p = rospy.Subscriber("/mavros/local_position/pose", PoseStamped, pose_cb, queue_size=5)
sub_o = rospy.Subscriber("/Odometry", Odometry, odom_cb, queue_size=5) if check_odom else None

deadline = time.monotonic() + 6.0
while time.monotonic() < deadline:
    if state["pose"] >= 2 and (not check_odom or state["odom"] >= 2):
        break
    time.sleep(0.05)

sub_p.unregister()
if sub_o is not None:
    sub_o.unregister()

if state["pose"] < 2:
    print("[ERROR] 6s 内未检测到持续的 /mavros/local_position/pose，请先确认 MAVROS 与飞控 EKF2 正常。", file=sys.stderr)
    sys.exit(2)
if check_odom and state["odom"] < 2:
    print("[ERROR] 6s 内未检测到持续的 /Odometry，请先确认 livox_ws (FAST-LIO) 已正常启动（或附加 --skip-odom-check）。", file=sys.stderr)
    sys.exit(3)

print("[INFO] 定位流预检通过: /mavros/local_position/pose({} 帧){}".format(
    state["pose"], ", /Odometry({} 帧)".format(state["odom"]) if check_odom else ""))
PYEOF
    then
        exit 1
    fi
else
    echo "[WARN] 未找到 python3/python，跳过定位流预检。"
fi

LOG_DIR="${SCRIPT_DIR}/logs"
mkdir -p "${LOG_DIR}"
TIMESTAMP="$(date +%Y%m%d_%H%M%S)"
CTRL_LOG="${LOG_DIR}/physical_ctrl_${TIMESTAMP}.log"

CTRL_PID=""
CLEANED_UP=false

cleanup() {
    if [ "${CLEANED_UP}" = true ]; then
        return
    fi
    CLEANED_UP=true
    echo ""
    if [ -n "${CTRL_PID}" ] && kill -0 "${CTRL_PID}" 2>/dev/null; then
        echo "[INFO] 正在关闭 uav_ctrl (PID: ${CTRL_PID})..."
        kill -TERM "${CTRL_PID}" 2>/dev/null || true
        for _ in $(seq 1 50); do
            if ! kill -0 "${CTRL_PID}" 2>/dev/null; then
                break
            fi
            sleep 0.1
        done
        kill -KILL "${CTRL_PID}" 2>/dev/null || true
    fi
    echo "[INFO] 已退出。uav_ctrl 日志保存在: ${CTRL_LOG}"
}

trap cleanup INT TERM EXIT

echo "[1/2] 后台启动 uav_ctrl 实机安全执行底座 (if_physical:=true, 日志: ${CTRL_LOG})..."
roslaunch --wait uav_ctrl ctrl.launch if_physical:=true >"${CTRL_LOG}" 2>&1 &
CTRL_PID=$!
sleep 2

if ! kill -0 "${CTRL_PID}" 2>/dev/null; then
    echo "[ERROR] uav_ctrl 启动失败，最近日志如下："
    tail -n 20 "${CTRL_LOG}"
    exit 1
fi

echo "[2/2] 前台启动极简任务模板 (${DEMO_LAUNCH})..."
echo "[INFO] 请确认周围安全，随后通过遥控器解锁并切入 OFFBOARD 模式。"
roslaunch --wait uav_demo "${DEMO_LAUNCH}"
