# uav_sim · PX4 SITL 与 Gazebo Classic

需要 ROS Noetic、MAVROS（含 GeographicLib 数据）、gazebo_ros，以及匹配的外部 PX4-Autopilot 和 mavlink_sitl_gazebo 源码与已编译的 SITL / Gazebo Classic 插件。模板使用 PX4 的 `launch/posix_sitl.launch`。参考验证环境为 Gazebo 11.15.1、MAVROS 1.20.1、PX4 源码 8e658a6e2d。使用其他版本时检查启动文件、模型路径及 MAVLink 端口。

```bash
cd ~/uav_base_ws
export PX4_ROOT="$HOME/PX4-Autopilot"
bash start_sim_demo.sh --headless
# 在另一个终端查看仿真
export ROS_MASTER_URI=http://127.0.0.1:11321
rostopic echo /uav_ctrl/state
```

脚本保留已配置的源码路径，在需要时从 PX4_ROOT 加载 Gazebo 环境。Master 和 Gazebo 使用本地端口 11321、11355，拒绝复用已有实例。退出时只清理本次记录的进程。MAVLink 使用独立的仿真链路，勿与实际飞控共用链路或端口。

有桌面时直接运行 `bash start_sim_demo.sh` 即可显示 Gazebo 窗口。任务结束或按一次 Ctrl+C 后，脚本先请求 `/gazebo_gui` 关闭 ROS 连接，再停止控制器和仿真，最后关闭 rosout 和 Master。手动关闭窗口只会退出客户端。无头模式跳过窗口清理。

Gazebo Classic 的窗口进程和启动它的包装脚本可能分别退出。脚本给 roslaunch 留出 4 秒处理 SIGINT、2 秒处理 SIGTERM，随后检查携带本次启动标记的残留节点。如果窗口卡住，等脚本打印日志路径后再重启。排查时查看 `logs/sim_*.log` 和对应 ROS 日志中的 `gazebo_gui`、`SIGTERM`、`SIGKILL` 记录。直接强制终止启动脚本本身会跳过退出清理。

使用独立赛事任务时运行 `bash start_sim.sh --headless`，只启动环境和控制器，不自动解锁。需要仿真自动切换与解锁时附加 `--auto-start`。使用独立任务时在另一终端执行 `bash start_demo.sh --sim --cpp` 或 `bash start_demo.sh --sim --py`。任务进程退出后平台继续运行，按 Ctrl+C 清理。

仅需要环境时，可在已配置的仿真 ROS 图中使用 `roslaunch uav_sim sim.launch gui:=false interactive:=false`，该 launch 不会启动控制器和任务。它提供 MAVROS 与 `map → base_link`，未模拟实机的雷达、点云、相机或 FAST-LIO 参考系。
