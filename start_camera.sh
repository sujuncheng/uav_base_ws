#!/bin/bash
# 仅启动摄像头或标定工具，不启动雷达、飞控或控制器。
set -eo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")"
vehicle=""
calibrate=false
args=()
while (( $# )); do
    case "$1" in
        --vehicle)
            [[ -n "${2:-}" ]] || { echo "缺少 --vehicle 目录" >&2; exit 2; }
            vehicle="$(cd "$2" && pwd -P)"
            shift ;;
        --calibrate) calibrate=true ;;
        *) args+=("$1") ;;
    esac
    shift
done
if [[ ! -f devel/setup.bash ]]; then
    echo "请先在工作空间执行 catkin_make -j8 --pkg uav_cam" >&2
    exit 1
fi
# shellcheck disable=SC1091
source devel/setup.bash
if [[ -n "$vehicle" && ! -f "$vehicle/camera/camera.yaml" ]]; then
    echo "缺少相机配置。已有机体可执行 python3 scripts/vehicle.py init-camera \"$vehicle\"" >&2
    exit 2
fi
if $calibrate; then
    if [[ -n "$vehicle" ]]; then args=(--vehicle "$vehicle" "${args[@]}"); fi
    exec rosrun uav_cam calibrate_camera.py "${args[@]}"
fi
if [[ -n "$vehicle" ]]; then args=("vehicle:=$vehicle" "${args[@]}"); fi
exec roslaunch uav_cam camera.launch "${args[@]}"
