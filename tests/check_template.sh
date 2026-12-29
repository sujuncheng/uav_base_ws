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
bash build.sh full
catkin_make run_tests_uav_ctrl -j4
catkin_test_results build/test_results
catkin_make install -j4
(
    # shellcheck disable=SC1091
    source install/setup.bash
    for name in uav_lio_common livox_ros_driver2 fast_lio lidar_imu_init px4_realsense_bridge \
                uav_bringup uav_client uav_sim uav_cam uav_servo uav_demo uav_ctrl; do
        test "$(rospack find "$name")" = "$PWD/install/share/$name"
    done
    for binary in fast_lio/fastlio_mapping lidar_imu_init/fastlio_mapping_c \
                  px4_realsense_bridge/px4_realsense_bridge_node livox_ros_driver2/livox_ros_driver2_node; do
        test -x "install/lib/$binary"
    done
    python3 -c 'from uav_client import run_waypoints_and_land'
    roslaunch --nodes uav_bringup communication.launch
    roslaunch --nodes uav_bringup localization.launch
    roslaunch --nodes lidar_imu_init livox_mid360.launch
    for model in MID360 MID360s MID360l; do
        roslaunch --nodes livox_ros_driver2 "msg_$model.launch"
        roslaunch --nodes livox_ros_driver2 "rviz_$model.launch"
    done
    test -s install/include/uav_lio_common/lio_output.hpp
    test -s install/share/uav_sim/launch/sim.launch
    test -s install/share/uav_sim/worlds/empty.world
    roslaunch --nodes uav_cam camera.launch
    test -s install/share/uav_cam/calibration/checkerboard_A4_9x6_25mm.pdf
    rosrun uav_cam calibrate_camera.py --help >/dev/null
    roslaunch --nodes uav_servo servo.launch
    roslaunch --nodes uav_ctrl ctrl.launch
    roslaunch --nodes uav_demo waypoint_cpp.launch
    roslaunch --nodes uav_demo waypoint_py.launch
    python3 tests/test_peripherals.py
    python3 tests/test_camera_calibration.py
    python3 tests/test_profiles.py
)
python3 tests/test_supervisor.py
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
