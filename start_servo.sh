#!/usr/bin/env bash
# Resolve a measured airframe before rosserial opens its device.
set -eo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")"
if [[ $# != 2 || $1 != --vehicle ]]; then
    echo 'Usage: bash start_servo.sh --vehicle config/vehicles/<机体>' >&2
    exit 2
fi
vehicle="$(cd "$2" && pwd -P)"
python3 scripts/vehicle.py servo "$vehicle"
if [[ ! -r devel/setup.bash ]]; then
    echo "请先构建包含 uav_servo 的底座" >&2
    exit 1
fi
# shellcheck disable=SC1091
source devel/setup.bash
exec roslaunch uav_servo servo.launch "vehicle:=$vehicle"
