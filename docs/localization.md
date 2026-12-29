# Livox Mid360 系列 + PX4 雷达标定、建图与定位工作空间 (`uav_base_ws`)

## 工作空间简介

本工作空间基于 ROS 1 Catkin，面向 Livox MID360、MID360S、MID360L、PX4 飞控和 MAVROS。每次使用一台雷达，三种型号共用同一套点云、飞控 IMU 和定位接口。当前定位流程不支持多台雷达同时融合。FAST-LIO 从启动位置开始估计相对位姿，维护当前运行的局部地图。工作空间未接入已有地图重定位或回环优化，重新启动后需重新建立坐标基准。

### 数据链路与核心模块

```text
Livox 雷达 (/livox/lidar) ─────┐
                               ├──► FAST-LIO (/Odometry) ──► px4_realsense_bridge (/mavros/odometry/out) ──► PX4 EKF2
PX4 飞控 (/mavros/imu/data_raw)┘         ▲
                                         │ (外参 + 时间偏移)
                                 LiDAR_IMU_Init 标定结果
```

### 目录结构

本文路径相对工作空间根目录。下文标定和点云路径适用于源码编译的 devel 模式。安装版默认写入 `$ROS_HOME/fast_lio/` 和 `$ROS_HOME/lidar_imu_init/`，未设 ROS_HOME 时使用 `~/.ros`。两种部署都可通过 `UAV_DATA_DIR` 指定可写的绝对根目录，按包名分目录存放 Log、PCD 和标定 result。使用自定义目录时以节点输出路径为准。

机体配置可通过 [独立机体档案](../config/vehicles/README.md) 管理。使用 `--vehicle` 时，网络配置、标定输入、建图外参和数据路径按档案选取。下文源码路径用于未选档案的兼容方式。见 [统一基础工作空间](../README.md)。各子包的详细说明请查看对应目录下的中文 `README.md`。

---

## 使用前准备

### 安装 Livox-SDK2

三款共用时建议使用 1.5.2（官方提交 `c0796f0`）。1.5.0 起支持 MID360L。已有 1.4.3 的环境仍可编译并使用 MID360 和 MID360S，选择 MID360L 会提示升级。驱动静态链接 SDK，升级后必须重新编译。仓内 ROS1 驱动已合入官方 `2144554` 的 L 型号配置和启动入口，保留了本仓的消息检查、设备过滤和档案参数。

可在用户目录安装 SDK，无需覆盖系统版本。在 Ubuntu 20.04 下将 `sdk_src` 指向官方源码目录。若本机已有 1.5.2 的安装目录，只需将 `LIVOX_SDK2_ROOT` 指向该目录。

```bash
sdk_src=/mnt/f/Projects/Livox/Livox-SDK2  # WSL 示例，机载端替换为本机源码路径
export LIVOX_SDK2_ROOT="$HOME/.local/opt/livox-sdk2-1.5.2"
cmake -S "$sdk_src" -B "$HOME/.cache/livox-sdk2-build"
cmake --build "$HOME/.cache/livox-sdk2-build" --parallel 4
cmake --install "$HOME/.cache/livox-sdk2-build" --prefix "$LIVOX_SDK2_ROOT"
```

在同一终端执行下方工作空间构建。`LIVOX_SDK2_ROOT` 应包含 `include/` 和 `lib/liblivox_lidar_sdk_static.a`。构建时检查 `Livox-SDK2:` 打印的静态库路径。Catkin 会缓存所选路径，清空构建目录或运行临时工作空间的离线测试时需重新导出该变量。切回系统版本可用 `LIVOX_SDK2_ROOT=/usr/local bash build.sh localization`。

### 核对设备和依赖

1. 安装 `mavros`、`mavros_extras`、`pcl_ros`、`eigen_conversions`、`tf2_ros`、`ceres-solver` 等 ROS1 依赖。
2. 按[机体档案](../config/vehicles/README.md)配置 `lidar.json`。不使用档案时按型号编辑 `src/livox_ros_driver2/config/` 下的 JSON。MID360 的模板使用对象式 `host_net_info`，S 和 L 使用数组。三款的 `lidar_summary_info.lidar_type` 都是 `8`。
3. 默认飞控串口为 `/dev/ttyACM0:921600`，可用 `--fcu` 覆盖。确保当前用户拥有串口读写权限。
4. 请按所用固件核对 PX4 的外部定位输入、时钟、坐标系和融合状态。工作空间未修改 PX4 的融合参数。

---

## 编译工作空间

只使用雷达、标定、建图和通信时，执行以下命令即可。

```bash
source /opt/ros/noetic/setup.bash
rosdep install --from-paths src/livox_ros_driver2 src/FAST_LIO src/LiDAR_IMU_Init src/VIO src/uav_lio_common src/uav_bringup --ignore-src -r -y
bash build.sh localization
source devel/setup.bash
```

需要同时编译参考控制器和示例时，可在根目录使用以下完整构建方式。

```bash
# 方式一：完整编译，重置精简构建的白名单
bash build.sh full

# 方式二：使用驱动提供的构建脚本（支持增量编译，加 --clean 可清空缓存重编）
bash src/livox_ros_driver2/build.sh
bash src/livox_ros_driver2/build.sh --clean
```

---

## 离线回归测试

在 ROS Noetic 环境下安装上述依赖和 `rsync`。从根目录执行以下命令。低内存环境可在命令前加 `JOBS=2`。

```bash
bash tests/run_offline.sh
LIVOX_WS_PARALLEL=OFF bash tests/run_offline.sh
```

测试在 `/tmp` 下复制源码、启用标准库边界检查、编译六个定位相关包并启动独立的 ROS Master。测试驱动通过模拟 SDK 收包，不连接雷达或飞控。用合成数据检查驱动退出、数据预检、标定预测与求解、断流和时间回退、配准失败、桥接拒绝异常帧及超时恢复。失败时保留临时工作空间和日志。两条命令分别测试默认并行策略与强制串行匹配。

## 建图与定位使用方式

本脚本原生支持 **无图形化 SSH 远程终端**，无需桌面环境或 `gnome-terminal`：

```bash
# 默认使用 Mid360s 无界面启动（推荐用于 SSH / 机载电脑）
bash start_px4_LIO.sh

# 切换使用 Mid360 雷达启动
bash start_px4_LIO.sh --mid360 --vehicle config/vehicles/uav_mid360

# MID360L，使用已完成本机标定的独立档案
bash start_px4_LIO.sh --vehicle config/vehicles/uav_l

# 指定飞控串口与波特率（默认 /dev/ttyACM0:921600）
bash start_px4_LIO.sh --fcu /dev/ttyTHS1:921600

# 如在本地桌面环境需要 RViz 可视化，可附加 --rviz 参数
bash start_px4_LIO.sh --rviz

# 调试时允许 IMU 频率设置失败或实测频率偏低，仍需连接设备并收到有效数据
bash start_px4_LIO.sh --ignore-imu-rate
```

两个启动脚本共用 `scripts/start_livox.sh`，同时只运行一套流程。启动前会检查残留进程和串口权限。建图与标定都通过 MAVROS 请求 200 Hz 的 HIGHRES_IMU。请求成功后，以 `scripts/check_sensors.py` 在 ROS 端实测的频率为准。对实测约 150 Hz 的飞控，短时预检保留 10% 余量，最低接受 135 Hz。该值仅用于启动检查。

| 检查项 | 默认通过条件 |
| --- | --- |
| 采样窗口 | 10 秒内找到至少 1 秒的连续有效数据 |
| 雷达 | 至少 5 Hz，时间戳间隔和最近接收距今均不超过 300 ms |
| IMU | 至少 135 Hz，时间戳间隔和最近接收距今均不超过 50 ms |
| 时间戳 | 正值且递增。最新消息比 ROS 时钟最多早 500 ms 或晚 50 ms，两路最新时间戳相差不超过 300 ms |

`--ignore-imu-rate` 只放宽 IMU 设置失败和最低频率检查。预检会检查点数、坐标、帧内时间和 IMU 数值。通过预检只代表当前数据可用，无法证明硬件同步精度。运行期间，建图、桥接或驱动退出后，平台保留 MAVROS 和 ROS Master，停止其余定位进程。标定和建图启动前的传感器预检失败则清理本次启动的进程。日志保存在 `logs/`。

使用 `start_physical.sh` 时，飞控上锁后在平台窗口按一次 Ctrl+C。脚本等待新的 `/mavros/state`，确认连接且上锁后先关闭自己启动的控制器，再清理其余进程。飞控解锁或状态未知时保留控制器和通信，待状态恢复并上锁后再按 Ctrl+C。使用 `start_px4_LIO.sh` 时需先结束独立控制器，然后按 Ctrl+C 结束通信。

FAST-LIO 会丢弃 IMU 覆盖不全的扫描，遇到时间回退时清空待同步数据。配准失败时保留 IMU 预测，跳过当前帧的里程计、配准点云和地图插入。桥接拒绝零时间戳、重复、过期、超前以及无效位姿和协方差。已有输入后，连续 0.5 秒没有有效位姿会报告超时。

常用状态检查命令（新开 SSH 会话并 `source devel/setup.bash`）：

```bash
rostopic hz /mavros/imu/data_raw         # 观察飞控 IMU 的实际接收频率和最大间隔
rostopic hz /Odometry                    # 检查 FAST-LIO 输出频率（应约 10 Hz）
rostopic echo /mavros/local_position/pose # 查看飞控融合后的本地位置
```

> 如需在退出时保存建图点云，可将 `src/FAST_LIO/config/mid360.yaml` 中的 `pcd_save.pcd_save_en` 改为 `true`，按 `Ctrl+C` 退出后点云将保存至 `src/FAST_LIO/PCD/scans.pcd`。

---

## 对外接口契约（`start_px4_LIO.sh` 启动后）

本工作空间作为底层**定位与飞控通信底座**，各赛事的业务和控制工作空间只需按以下标准 ROS 话题、服务与坐标系进行对接，无需修改本仓库代码：

`start_px4_LIO.sh` 不启动控制器，不发送目标。自定义控制程序自行管理模式、数据时效和异常退出。只需建图和观测时可直接订阅下表中的话题。独立定位入口不会主动结束自定义控制进程，退出前请先结束该机体的控制会话。

`/localization/quality` 为 `std_msgs/String`。状态包括等待首帧 `WAITING`、正常 `OK`、位置方差超过 0.1 m² 的 `HIGH_VARIANCE`、帧或数据无效 `INVALID`、时戳异常 `INVALID_STAMP`、有效输入中断 `STALE`。桥接在高方差时仍保持转发，方便下游自行决定质量策略。收到首帧后，状态变化时发布并约每秒刷新一次。应同时检查消息时效，进程退出时收不到新的状态。转发成功不能证明飞控已采纳这帧数据。

### 1. 下游常用订阅话题（状态与定位输出）

| 话题名 | 消息类型 | 频率（约） | 说明 |
| :--- | :--- | :---: | :--- |
| `/mavros/state` | `mavros_msgs/State` | 1 Hz | 飞控连接状态、解锁状态（`armed`）与飞行模式（`mode`，如 `OFFBOARD`） |
| `/mavros/local_position/pose` | `geometry_msgs/PoseStamped` | 30~50 Hz | **飞控 EKF2 融合后的本地位姿**（业务控制首选，坐标系 `map` / ENU） |
| `/mavros/local_position/velocity_local` | `geometry_msgs/TwistStamped` | 30~50 Hz | 飞控本地坐标系速度 |
| `/mavros/imu/data_raw` | `sensor_msgs/Imu` | 约 150 Hz（本机实测） | 启动脚本通过 `set_message_interval 105 200` 请求 200 Hz，实际频率取决于飞控和链路 |
| `/Odometry` | `nav_msgs/Odometry` | 10 Hz | FAST-LIO 实时激光-惯性里程计（`camera_init` → `body`） |
| `/mavros/odometry/out` | `nav_msgs/Odometry` | 10 Hz | 经 `px4_realsense_bridge` 转发给 PX4 EKF2 的外部里程计（`odom` → `base_link`） |
| `/livox/lidar` | `livox_ros_driver2/CustomMsg` | 10 Hz | MID360、MID360S、MID360L 共用的自定义格式点云 |
| `/livox/imu` | `sensor_msgs/Imu` | 以实测为准 | 雷达内置 IMU（加速度单位为 `g`），默认定位使用飞控 IMU |
| `/cloud_registered` | `sensor_msgs/PointCloud2` | 10 Hz | FAST-LIO 去畸变后的世界系配准点云（`camera_init`） |
| `/cloud_registered_body` | `sensor_msgs/PointCloud2` | 10 Hz | FAST-LIO 去畸变后的机体系点云（`body`，可用于局部避障/规划） |

### 2. 下游常用发布话题与服务（飞控控制入口）

| 话题 / 服务名 | 类型 | 说明 |
| :--- | :--- | :--- |
| `/mavros/setpoint_position/local` | `geometry_msgs/PoseStamped` | 局部位置控制目标（`OFFBOARD` 模式下需持续发布 ≥ 2 Hz，推荐 20~50 Hz） |
| `/mavros/setpoint_raw/local` | `mavros_msgs/PositionTarget` | 位置/速度/偏航角混合控制入口（高级控制/视觉伺服常用） |
| `/mavros/cmd/arming` | `mavros_msgs/CommandBool` | 飞控解锁 / 上锁服务 |
| `/mavros/set_mode` | `mavros_msgs/SetMode` | 切换飞行模式服务（如 `OFFBOARD`、`AUTO.LAND`） |
| `/mavros/cmd/land` | `mavros_msgs/CommandTOL` | 飞控自主降落服务 |
| `/mavros/param/set` | `mavros_msgs/ParamSet` | 动态修改 PX4 参数服务（如速度限幅 `MPC_XY_VEL_MAX` 等） |

### 3. 坐标系与 TF 约定

- `camera_init` 使用 FAST-LIO 启动时的局部参考系。当前静态 TF 将 `map`、`odom` 和 `camera_init` 设为同一原点和方向。桥接只修改帧名，未做航向对准或安装偏移补偿。实机需核对参考系方向与机体安装关系。
- **机体坐标系**：遵循 **FLU**（`base_link` / `body`，X 机头前、Y 机身左、Z 机身上；隐含飞控 IMU 安装方向与机体 FLU 一致）。
- **完整 TF 树**：
  - 静态 TF：`map` → `odom` → `camera_init`（零偏移静态变换，由 `px4_realsense_bridge` 的 `bridge_lidar.launch` 发布）；
  - 动态 TF：`map` → `base_link`（MAVROS 发布）、`camera_init` → `body`（FAST-LIO 发布）、`body` → `livox_frame`（FAST-LIO 按标定/在线外参 `offset_R_L_I`、`offset_T_L_I` 同步发布，使 `/livox/lidar` 与 `/cloud_registered_body` 可直接接入下游 TF 变换）。

---

## PX4 外部定位接口的验证范围

- 默认雷达发布目标为 10 Hz，桥接按有效里程计帧转发。FAST-LIO 的 `twist` 未提供有效速度。请按目标固件核对外部定位所需的频率和融合项，并用飞控日志确认实际接收和融合状态。
- 桥接的 `/mavros/companion_process/status` 反映 ROS 端检查结果。MAVROS 连接、PX4 融合与后续动作需单独验证。
- 驱动对 PTP、gPTP 或 GPS 时间类型使用设备时间戳，其余使用主机系统时钟。FAST-LIO 从 IMU 消息时间减去 `common.time_offset_lidar_to_imu`。这个时间偏移与从建图到飞控的端到端延迟需要分别核对。

---

## 室内 / 竞赛小场地参数调优参考

默认参数兼顾通用场景与下游避障/规划订阅，如在室内小场地或算力受限机载电脑上运行，可按需调整 `src/FAST_LIO/config/mid360.yaml` 与 `src/FAST_LIO/launch/mapping_mid360.launch`：

| 参数 | 当前默认值 | 室内/竞赛建议 | 说明 |
| :--- | :---: | :---: | :--- |
| `preprocess.blind` | `0.2` m | `0.3 ~ 0.5` m | 滤除机臂、桨叶或机架近距遮挡点（按实际机架半径调整） |
| `mapping.det_range` | `100.0` m | `20.0 ~ 40.0` m | 用于局部地图滑窗移动判断，不直接过滤远距离点 |
| `filter_size_surf` / `filter_size_map` (`mapping_mid360.launch`) | `0.5` m | `0.2 ~ 0.3` m | 室内精细障碍物场景减小体素尺寸可提升建图与配准精度（CPU 占用会略增） |
| `cube_side_length` (`mapping_mid360.launch`) | `1000` m | `100 ~ 200` m | 小场地可缩小局部地图滑动窗边长 |
| `publish.dense_publish_en` | `true` | 无 RViz/无稠密建图需求时可设 `false` | 降低 `/cloud_registered` 点云点数以节省机载 CPU 与带宽 |

---

## 雷达参数标定

请先确保没有其他 MAVROS 节点占用飞控串口，然后在工作空间根目录执行：

```bash
# 默认使用 Mid360s 无界面启动（推荐用于 SSH，当前终端直接显示标定进度条）
bash start_calibration.sh

# 切换使用 Mid360 雷达标定
bash start_calibration.sh --mid360

# MID360L，使用已核对网络地址和串口的档案
bash start_calibration.sh --vehicle config/vehicles/uav_l

# 指定飞控串口与波特率（默认 /dev/ttyACM0:921600）
bash start_calibration.sh --fcu /dev/ttyTHS1:921600

# 如需 RViz 可视化
bash start_calibration.sh --rviz
```

标定模式自动关闭里程计桥接（`enable_bridge:=false`）。采集开始后若传感器时间不连续，或采集超过 10 分钟仍未获得足够激励，程序会终止本次标定并保留上一次结果。

按终端进度提示完成数据采集后，请继续等待在线精标定完成。程序先写入 `Initialization_result.txt.tmp`，只有精标定完成且写入成功才会替换 `src/LiDAR_IMU_Init/result/Initialization_result.txt`。提前退出时原文件仍可能存在，请核对终端的保存提示和文件修改时间。

标定计算结果格式如下：

```txt
Initialization result:
Rotation LiDAR to IMU (degree)     =  0.886870 10.266216 -0.007761
Translation LiDAR to IMU (meter)   =  0.027161 -0.006014  0.102472
Time Lag IMU to LiDAR (second)     = -0.007178
Bias of Gyroscope  (rad/s)         = 0.008346 0.006220 0.005176
Bias of Accelerometer (meters/s^2) = -0.008032  0.008724  0.011756
Gravity in World Frame(meters/s^2) =  1.725791 -0.076433 -9.656702

Homogeneous Transformation Matrix from LiDAR to IMU:
 0.983993  0.002894  0.178186  0.027161
-0.000133  0.999880 -0.015501 -0.006014
-0.178209  0.015229  0.983875  0.102472
 0.000000  0.000000  0.000000  1.000000


Refinement result:
Rotation LiDAR to IMU (degree)     =  0.546578 10.240881 -0.436013
Translation LiDAR to IMU (meter)   = 0.036237 0.006521 0.128614
Time Lag IMU to LiDAR (second)     = -0.007178
Bias of Gyroscope  (rad/s)         = -0.000238 -0.003146  0.002846
Bias of Accelerometer (meters/s^2) = -0.006443  0.011003  0.006807
Gravity in World Frame(meters/s^2) =  1.726138 -0.074606 -9.650361

Homogeneous Transformation Matrix from LiDAR to IMU:
 0.984043  0.009305  0.177688  0.036237
-0.007488  0.999913 -0.010891  0.006521
-0.177774  0.009387  0.984027  0.128614
 0.000000  0.000000  0.000000  1.000000
```

将后半部分 `Refinement result` 中的三项参数填入所选机体的 `mapping.yaml`。沿用默认配置时对应 `src/FAST_LIO/config/mid360.yaml`。

1. **`extrinsic_T`**：齐次矩阵最后一列的前三个数字，例如 `[0.036237, 0.006521, 0.128614]`；
2. **`extrinsic_R`**：齐次矩阵左上角的 3×3 旋转矩阵，例如：
   ```yaml
   [ 0.984043,  0.009305,  0.177688,
    -0.007488,  0.999913, -0.010891,
    -0.177774,  0.009387,  0.984027]
   ```
3. **`time_offset_lidar_to_imu`**：对应 `Time Lag IMU to LiDAR (second)`，直接保留原符号填入（例如 `-0.007178`）。

记录机型编号、安装方式与标定日期，单独归档原始结果。使用机体档案时执行 `bash start_px4_LIO.sh --vehicle config/vehicles/uav_01` 重新启动。沿用源码配置的 Mid360s 仍可直接执行 `bash start_px4_LIO.sh`。
