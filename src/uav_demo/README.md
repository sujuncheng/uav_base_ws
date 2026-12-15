# uav_demo（精简上层任务模板）

本功能包是**纯粹的上层任务业务模板**（C++ 与 Python 双版本 1:1 对齐，共用 `config/waypoints.yaml`），**不包含任何 MAVROS 底层样板、OFFBOARD 心跳、插值、看门狗或围栏代码**——所有底层安全执行全部交由独立可插拔的 `uav_ctrl` 节点负责。内置启动期航点配置校验、单点执行超时保护（`waypoint_timeout`）以及飞手接管/故障不自动续飞开关（`abort_on_interrupt`）。

开发新赛事或新项目（如视觉目标识别、速度伺服对准、舵机投放、避障调度）时，直接复制本包即可在极简框架上快速编写业务逻辑。

## 目录结构

```text
uav_demo/
├── CMakeLists.txt
├── package.xml
├── config/waypoints.yaml         # 坐标系标识、超时/中断安全参数与航点列表
├── launch/
│   ├── waypoint_cpp.launch       # 启动 C++ 版任务节点
│   └── waypoint_py.launch        # 启动 Python 版任务节点
├── src/waypoint_demo.cpp         # C++ 任务模板（~185 行，含配置预检/超时/防续飞）
└── scripts/waypoint_demo.py      # Python 任务模板（~185 行，与 C++ 版 1:1 对齐）
```

## 拓展业务的 3 个标准接入口

在航点循环中随时插入业务即可，**永远无需修改 `uav_ctrl`**：
- **定点飞往目标**：发布 `geometry_msgs/PoseStamped` 至 `/uav_ctrl/cmd_pose`；
- **视觉伺服微调（对准目标/穿环）**：发布 `geometry_msgs/TwistStamped`（`frame_id="base_link"` 为机体系 FLU）至 `/uav_ctrl/cmd_vel`（停止发送 0.5 s 后底层自动刹停悬停）；
- **舵机投放**：发布 `geometry_msgs/Point` 或 `std_msgs/Int32MultiArray` 至 `/arduino_ros`（`uav_servo`）。

## 单独启动方式（需先启动 `uav_ctrl`）

```bash
source devel/setup.bash
roslaunch uav_demo waypoint_cpp.launch
# 或
roslaunch uav_demo waypoint_py.launch
```
