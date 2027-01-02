#!/usr/bin/env bash
# 每个测试独立网络 / PID 空间，仅启用回环，绝不复用当前实机 Master。
set -eo pipefail
cd "$(dirname "$0")/.."
# shellcheck disable=SC1091
source devel/setup.bash
mkdir -p logs
export ROS_HOME
ROS_HOME="$(mktemp -d "$PWD/logs/regression.XXXXXXXX")"
export ROS_IP=127.0.0.1 ROS_MASTER_URI=http://127.0.0.1:11311
unset ROS_HOSTNAME
cases=(freshness authority slow_worker sim_session touchdown_ok touchdown_reject touchdown_loss touchdown_takeover touchdown_native touchdown_early_lock hover_cpp hover_py reject_cpp reject_py slow_cpp slow_py watch_cpp watch_py no_odom stale_cpp stale_py bridge_reject bridge_exit bridge_variance bridge_unpaired platform_idle platform)
if (($#)); then cases=("$@"); fi
for test_case in "${cases[@]}"; do
    echo "Testing $test_case"
    # 在隔离的子 shell 中展开测试环境变量。
    # shellcheck disable=SC2016
    unshare -Urnpf --mount-proc bash -ec '
        ip link set lo up
        roscore >"$ROS_HOME/master-$1.log" 2>&1 &
        for _ in $(seq 1 50); do
            if ss -ltn | grep -q ":11311 "; then break; fi
            sleep 0.1
        done
        exec timeout -k 2 42 python3 -u tests/flight_regression.py "$1"
    ' test "$test_case"
done
