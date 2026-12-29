#!/usr/bin/env bash
# 两种启动入口均由 rosrun 直接返回任务节点的退出码。
run_waypoints() (
    mkdir -p logs || exit 1
    exec 7>logs/mission.lock || exit 1
    flock -n 7 || { echo "[ERROR] 已有任务脚本运行"; exit 1; }
    local nodes
    nodes="$(timeout 4 rosnode list)" || exit 1
    if grep -qx '/waypoint_demo' <<<"$nodes"; then
        echo "[ERROR] 已有航点任务，拒绝替换其参数"
        exit 1
    fi
    local language=--cpp
    if [[ "$1" == "waypoint_py.launch" ]]; then language=--py; fi
    local config="${2:-$SCRIPT_DIR/src/uav_demo/config/waypoints.yaml}"
    exec rosrun uav_demo run_mission.py "$language" "$config" __name:=waypoint_demo
)

check_inputs() {
    timeout "$1" python3 "$SCRIPT_DIR/scripts/check_inputs.py" "$2" "${CONTROL_CONFIG:-$SCRIPT_DIR/src/uav_ctrl/config/uav_ctrl.yaml}"
}

# The platform needs its own child PID. The legacy mission must leave the
# controller in a separate session even if the mission exits or is interrupted.
start_controller() {
    mkdir -p logs || return 1
    if [[ "${3:-}" == platform ]]; then
        start_controller_locked "$@" 8>logs/controller.lock
    else
        (start_controller_locked "$@") 8>logs/controller.lock
    fi
}

# Scope fd 8 to the startup and its launcher, never the platform's main loop.
start_controller_locked() {
    local nodes CTRL_LOG
    local profile="$1" odom_override="$2"
    flock -n 8 || { echo "[ERROR] 另一控制器已启动或启动中"; return 1; }
    nodes="$(timeout 5 rosnode list)" || { echo "[ERROR] 无法连接实机 ROS Master"; return 1; }
    if grep -Eq '^/(uav_ctrl_node|waypoint_demo)$' <<<"$nodes" || pgrep -x uav_ctrl_node >/dev/null; then
        echo "[ERROR] 已有控制器或任务，拒绝重复启动。请确认现有任务及飞控状态。"
        return 1
    fi
    if [[ "$odom_override" == false ]]; then
        echo "[WARN] 本次明确关闭外部里程计预检和看门狗"
    fi
    check_inputs 12 "$profile" || return 1
    CTRL_LOG="$SCRIPT_DIR/logs/physical_ctrl_$(date +%Y%m%d_%H%M%S)_${BASHPID}.log"
    # 独立会话，不让前台任务的信号或父 shell 退出中断飞行处置。
    local config="${CONTROL_CONFIG:-$SCRIPT_DIR/src/uav_ctrl/config/uav_ctrl.yaml}"
    setsid roslaunch --wait uav_ctrl ctrl.launch config_file:="$config" if_physical:=true use_ext_odom:="$odom_override" \
        goal_heartbeat_timeout:=1.0 9>&- </dev/null >"$CTRL_LOG" 2>&1 &
    CTRL_PID=$!
    echo "[INFO] 独立控制器 roslaunch PID=$CTRL_PID，日志 $CTRL_LOG"
    if [[ "${3:-}" == platform ]]; then
        echo "[INFO] 飞控上锁后，在本平台窗口按 Ctrl+C 将依次关闭控制器、定位和通信。"
    else
        echo "[INFO] 任务退出不终止控制器。确认飞控上锁且无需继续处置后，用 rosnode kill /uav_ctrl_node 停止。"
    fi
    for _ in $(seq 1 20); do
        if ! kill -0 "$CTRL_PID" 2>/dev/null; then
            tail -n 20 "$CTRL_LOG"; return 1
        fi
        if timeout 2 rosnode ping -c 1 /uav_ctrl_node >/dev/null 2>&1; then
            return 0
        fi
        sleep 0.2
    done
    echo "[ERROR] 控制器未就绪，请检查 $CTRL_LOG"
    return 1
}
