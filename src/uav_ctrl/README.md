# uav_ctrl（独立可插拔飞控安全执行底座）

本功能包将所有底层 PX4 飞控安全与执行逻辑独立为一个**可选工具节点**，**100% 使用 ROS 标准内置消息（零自定义 `.msg`、零 C++ 库链接依赖）**。上层业务节点（无论 C++ 还是 Python）只需通过标准话题发送目标位姿或速度指令即可安全飞行；如不需要本层，直接不启动本节点即可直连 `/mavros/*`。

## 内置安全与控制能力

- **非阻塞有限状态机与异步服务**：`WAIT_FCU → PRE_OFFBOARD → WAIT_OFFBOARD → HOVER / POSE_CTRL / VEL_CTRL → LANDING`（含 `FAILSAFE`）；所有 MAVROS 降落/切模式/解锁服务均在独立后台线程异步执行，避免阻塞 20 Hz 控制环；主循环采用实测 `dt` 并带超时告警。
- **平滑位置控制**：水平/垂直速度协同限速（`cruise_speed_xy` / `cruise_speed_z`）、Carrot 领先距离平滑线性衰减、最短角 Yaw 平滑转向、带 `1.5×` 滞回的到点悬停判定。
- **视觉伺服速度接口**：`/uav_ctrl/cmd_vel` 同时支持机体系 FLU（`base_link`/`body`）与世界系 ENU（`""`/`map`），严格白名单校验、带速度限幅与超时自动刹停悬停（`vel_cmd_timeout`）。
- **实机级安全护栏**：`NaN`/`Inf` 过滤、`frame_id` 白名单拒收、双重定位看门狗（MAVROS Pose + 实机外部 SLAM `/Odometry`）+ `header.stamp` 冻结检测、电子围栏（拒收越界点 + 越界原地急停）、降落期防断流且飞手接管立刻让权。

## 标准对外接口（零自定义 `.msg`）

| 话题 / 服务 | 类型 | 方向 | 说明 |
| :--- | :--- | :---: | :--- |
| `/uav_ctrl/cmd_pose` | `geometry_msgs/PoseStamped` | 订阅 | 发送目标点 `(x, y, z)` 及可选偏航四元数（`frame_id` 白名单 `""`/`"takeoff"`/`"map"`；四元数全 0 保持航向；需握手回执须填唯一非零 `stamp`） |
| `/uav_ctrl/cmd_vel` | `geometry_msgs/TwistStamped` | 订阅 | 发送速度微调 `linear.(x,y,z)` 与 `angular.z`（`frame_id` 白名单 `""`/`"map"`/`"base_link"`/`"body"`，与 `cmd_pose` 互斥） |
| `/uav_ctrl/land` | `std_srvs/Trigger` | 服务 | 触发安全降落（支持飞手随时接管让权） |
| `/uav_ctrl/hover` | `std_srvs/Trigger` | 服务 | 立刻原地刹停悬停 |
| `/uav_ctrl/ready` | `std_msgs/Bool` | 发布 | `true` 表示飞控已连接、定位健康且处于 `OFFBOARD` 就绪状态 |
| `/uav_ctrl/arrived` | `std_msgs/Bool` | 发布 | `true` 表示当前 `cmd_pose` 目标点已稳定到达（调试用） |
| `/uav_ctrl/reached_stamp` | `std_msgs/Time` | 发布 | 目标到达时回执对应 `cmd_pose.header.stamp`（零竞态握手推荐） |
| `/uav_ctrl/rejected_stamp` | `std_msgs/Time` | 发布 | 目标越界/非法被拒时回执对应 `cmd_pose.header.stamp`（防上层死锁） |
| `/uav_ctrl/state` | `std_msgs/String` | 发布 | 当前内部状态名（调试监控用） |

## 单独启动方式

```bash
source devel/setup.bash
# 仿真模式（自动解锁切 OFFBOARD，跳过外部 /Odometry 看门狗）
roslaunch uav_ctrl ctrl.launch if_physical:=false

# 实机模式（等待飞手遥控器解锁切 OFFBOARD，自动启用 /Odometry 看门狗）
roslaunch uav_ctrl ctrl.launch if_physical:=true
```

## 运行单元测试（Google Test）

核心安全与数学算法位于 `include/uav_ctrl/uav_ctrl_math.hpp`，对应测试位于 `test/test_uav_ctrl_math.cpp`：

```bash
cd ~/uav_base_ws
# 编译并运行 uav_ctrl 单元测试
catkin_make run_tests_uav_ctrl
# 查看测试是否全部通过（返回码 0 表示全过）
catkin_test_results build/test_results
# 也可直接运行生成的测试二进制查看逐条详情
./devel/lib/uav_ctrl/test_uav_ctrl_math
```
