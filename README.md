# 无人机通用基础平台工作空间 (`uav_base_ws`)

## 工作空间简介

本工作空间是团队共用的 **无人机基础开发平台与通用外设工具集**（ROS1 Catkin），与底层雷达定位工作空间 `livox_ws` 完全解耦，采用 **“独立可插拔工具节点 + 纯标准 ROS 消息契约”** 设计（彻底告别 `fly_base` 类 C++ 静态库强耦合与单文件臃肿问题）。

### 分层解耦架构

```text
上层业务：uav_demo（精简 C++/Python 任务模板，或各独立赛事仓 mission_xxx_ws）
           │  只用 ROS 标准内置消息（PoseStamped / TwistStamped / Trigger / Bool）
           ▼
飞控安全执行层：uav_ctrl（可选、封版不动：异步 MAVROS、平滑插值、双重看门狗、围栏、防抢权降落）
           │  /mavros/*（标准 MAVROS 接口）
           ▼
底层定位/仿真层：livox_ws（实机 Mid360/s + FAST-LIO） 或 uav_sim（PX4 SITL 仿真）
```

> **零牵制原则**：`uav_ctrl` 与 `uav_cam`、`uav_servo` 一样只是独立运行的可选工具节点，零自定义 `.msg`、不强迫任何包链接 C++ 库。队友想用就启动它快速写 100 行业务代码；想换 `px4ctrl` 或自己直连 `/mavros/*`，直接不启动 `uav_ctrl` 即可。

### 目录结构

```text
uav_base_ws/
├── .gitignore                 # 工作空间 Git 忽略规则
├── README.md                  # 本说明文档与团队接口契约
├── start_sim_demo.sh          # 一键启动仿真 + uav_ctrl + uav_demo（支持无头 SSH）
├── start_physical_demo.sh     # 实机模式启动 uav_ctrl + uav_demo
└── src/
    ├── uav_sim/               # PX4 SITL + Gazebo 空场地基础仿真环境
    ├── uav_ctrl/              # 独立飞控安全执行底座（零自定义 msg、含 gtest 单元测试）
    ├── uav_demo/              # 精简上层定点任务模板（C++ / Python，带超时与防自动续飞保护）
    ├── uav_cam/               # 参数化 USB/OpenCV 相机图像发布节点
    └── uav_servo/             # Arduino + rosserial 舵机控制驱动、固件与测试脚本
```

---

## 团队标准接口契约（100% ROS 内置消息）

| 层级 / 模块 | 话题 / 服务名 | 消息类型 | 方向 | 说明 |
| :--- | :--- | :--- | :---: | :--- |
| **飞控底座 (`uav_ctrl`)** | `/uav_ctrl/cmd_pose` | `geometry_msgs/PoseStamped` | 订阅 | 目标位姿（`frame_id` 白名单 `""`/`"takeoff"`/`"map"`；四元数全 0 锁起飞航向；需握手回执须填唯一非零 `stamp`） |
| **飞控底座 (`uav_ctrl`)** | `/uav_ctrl/cmd_vel` | `geometry_msgs/TwistStamped` | 订阅 | 视觉伺服速度微调（`frame_id` 白名单 `""`/`"map"`/`"base_link"`/`"body"`，与 `cmd_pose` 互斥，超时自动刹停） |
| **飞控底座 (`uav_ctrl`)** | `/uav_ctrl/land` / `/uav_ctrl/hover` | `std_srvs/Trigger` | 服务 | 安全降落 / 立刻原地悬停 |
| **飞控底座 (`uav_ctrl`)** | `/uav_ctrl/ready` / `/uav_ctrl/arrived` | `std_msgs/Bool` | 发布 | 飞控是否处于 OFFBOARD 就绪 / 目标点是否到达 |
| **飞控底座 (`uav_ctrl`)** | `/uav_ctrl/reached_stamp` / `/uav_ctrl/rejected_stamp` | `std_msgs/Time` | 发布 | 到达/拒收目标时回执 `cmd_pose.header.stamp`（零竞态防死锁） |
| **飞控底座 (`uav_ctrl`)** | `/uav_ctrl/state` | `std_msgs/String` | 发布 | 当前内部状态名（`WAIT_OFFBOARD` / `HOVER` / `POSE_CTRL` / `VEL_CTRL` / `LANDING` 等） |
| **底层定位 (`livox_ws`/`uav_sim`)** | `/mavros/local_position/pose`, `/mavros/state`, `/Odometry` | MAVROS / `nav_msgs` | 底层 | 由 `uav_ctrl` 消费，也可供直控 MAVROS 的节点使用 |
| **相机 (`uav_cam`)** | `/usb_cam/image_raw`（可配置） | `sensor_msgs/Image` (`bgr8`) | 订阅 | 相机实时图像流 |
| **舵机 (`uav_servo`)** | `/arduino_ros` | `geometry_msgs/Point` (3路) / `std_msgs/Int32MultiArray` (6路) | 发布 | 发送各通道目标角度（`0~180°`） |

> **接口契约补充**：`/uav_ctrl/cmd_pose` 与 `/uav_ctrl/cmd_vel` 为**互斥模式**——切入 `cmd_vel` 会清除上一航点的到点确认状态并转入 `VEL_CTRL`；速度流停止 `vel_cmd_timeout`（默认 `0.5 s`）后自动刹停回 `HOVER`。切勿在等待航点 `reached_stamp` 期间混发 `cmd_vel`。

---

## 编译、单元测试与多工作空间叠加

```bash
cd ~/uav_base_ws
catkin_make

# 运行 uav_ctrl 单元测试（Google Test）并查看结果汇总
catkin_make run_tests_uav_ctrl
catkin_test_results build/test_results
```

在实机上叠加 `livox_ws`、`uav_base_ws` 与具体赛事工作空间：

```bash
source ~/livox_ws/devel/setup.bash
source ~/uav_base_ws/devel/setup.bash --extend
# source ~/mission_xxx_ws/devel/setup.bash --extend
```

---

## 快速上手

### 1. 定点飞行仿真（PX4 SITL + Gazebo）

```bash
bash start_sim_demo.sh            # C++ 任务模板（有桌面开 Gazebo，SSH 自动无头模式）
bash start_sim_demo.sh --py       # Python 任务模板
bash start_sim_demo.sh --headless # 强制无头 Gazebo 模式
```

### 2. 实机定点飞行（建议先拆桨联调 → 单点悬停 → 多点巡航）

1. 终端 1 启动定位底座：`cd ~/livox_ws && bash start_px4_LIO.sh`，确认 `/mavros/local_position/pose` 与 `/Odometry` 正常；
2. 终端 2 启动安全底座与任务模板（脚本会自动预检 `/mavros/local_position/pose` 与 `/Odometry` 持续输出，默认 `relative_z: false`、单点超时 `45 s` 且中断不自动续飞）：
   ```bash
   cd ~/uav_base_ws
   bash start_physical_demo.sh                   # C++ 任务模板
   bash start_physical_demo.sh --py              # Python 任务模板
   bash start_physical_demo.sh --skip-odom-check # 仅在不用外部 /Odometry 时跳过该项预检
   ```

### 3. 启动基础外设

```bash
roslaunch uav_cam camera.launch device_id:=0 width:=640 height:=480 fps:=30
roslaunch uav_servo servo.launch port:=/dev/ttyUSB0 baud:=57600
```
