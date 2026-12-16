#!/usr/bin/env bash
# Local CI entry point for a sourced ROS Noetic environment.
set -eo pipefail
cd "$(dirname "$0")/.."
if (( $# > 1 )); then exit 2; fi
case "${1:-}" in
    "") display_mode="" ;;
    --sitl) display_mode=--headless ;;
    --sitl-gui) display_mode=--gui; : "${DISPLAY:?需要可用的图形桌面}" ;;
    *) exit 2 ;;
esac
catkin_make -j4
catkin_make run_tests_uav_ctrl -j4
catkin_test_results build/test_results
catkin_make install -j4
(
    # shellcheck disable=SC1091
    source install/setup.bash
    for name in uav_sim uav_cam uav_servo uav_demo uav_ctrl; do
        test "$(rospack find "$name")" = "$PWD/install/share/$name"
    done
    test -s install/share/uav_sim/launch/sim.launch
    test -s install/share/uav_sim/worlds/empty.world
    roslaunch --nodes uav_cam camera.launch
    roslaunch --nodes uav_servo servo.launch
    roslaunch --nodes uav_ctrl ctrl.launch
    roslaunch --nodes uav_demo waypoint_cpp.launch
    roslaunch --nodes uav_demo waypoint_py.launch
    python3 tests/test_peripherals.py
)
bash tests/run_ros_tests.sh
if [[ -n "$display_mode" ]]; then
    for version in --cpp --py; do
        if [[ "$display_mode" == --gui ]]; then
            # 确认客户端实际注册，避免 GUI 启动失败时仅凭航点任务成功就通过。
            (
                export ROS_MASTER_URI=http://127.0.0.1:11321 ROS_IP=127.0.0.1
                unset ROS_HOSTNAME
                for _ in {1..30}; do
                    if timeout 2 rosnode ping -c 1 /gazebo_gui >/dev/null 2>&1; then exit 0; fi
                    sleep 1
                done
                exit 1
            ) &
            gui_probe=$!
            trap 'kill "$gui_probe" 2>/dev/null || true' EXIT
        fi
        timeout -k 40 180 bash start_sim_demo.sh "$display_mode" "$version"
        if [[ "$display_mode" == --gui ]]; then
            wait "$gui_probe" || { echo "Gazebo GUI 未响应" >&2; exit 1; }
            trap - EXIT
        fi
        if pgrep -lx 'gzclient|gzserver|px4|uav_ctrl_node' || ss -ltn | grep -E ':(11321|11355) '; then
            echo "仿真退出后仍有进程或端口占用" >&2
            exit 1
        fi
    done
fi
