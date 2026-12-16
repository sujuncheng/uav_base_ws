#!/usr/bin/env bash
# 两种启动入口均由 rosrun 直接返回任务节点的退出码。
run_waypoints() {
    local program=waypoint_demo_cpp
    if [[ "$1" == "waypoint_py.launch" ]]; then program=waypoint_demo.py; fi
    rosparam load "$SCRIPT_DIR/src/uav_demo/config/waypoints.yaml" /waypoint_demo || return 1
    rosrun uav_demo "$program" __name:=waypoint_demo
}

check_inputs() {
    timeout "$1" python3 "$SCRIPT_DIR/scripts/check_inputs.py" "$2" "$SCRIPT_DIR/src/uav_ctrl/config/uav_ctrl.yaml"
}
