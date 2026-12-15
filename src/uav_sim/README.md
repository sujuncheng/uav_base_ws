# uav_sim（PX4 SITL + Gazebo 基础仿真包）

本功能包提供极简、干净的 **PX4 SITL + Gazebo 空场地仿真环境**，对外暴露的 MAVROS 话题与 TF（`map` → `base_link`）与实机 `livox_ws` 完全一致，用于业务代码在无实机时的快速验证。

## 目录结构

```text
uav_sim/
├── CMakeLists.txt
├── package.xml
├── launch/sim.launch     # 启动 PX4 SITL、Gazebo 与 MAVROS
└── worlds/empty.world    # 标准空场地 Gazebo 世界文件
```

## 使用方式

前置条件：需已在当前终端或 `~/.bashrc` 中配置 PX4-Autopilot 的 Gazebo 与 ROS 环境路径。

```bash
source devel/setup.bash
# 默认带 Gazebo 图形界面启动
roslaunch uav_sim sim.launch

# 无图形化 SSH 终端下无头启动
roslaunch uav_sim sim.launch gui:=false

# 指定初始位置或自定义世界文件
roslaunch uav_sim sim.launch x:=0 y:=0 z:=0 world_name:=empty.world
```
