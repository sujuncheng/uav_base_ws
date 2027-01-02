# uav_base_ws · Livox 定位、点云建图与 MAVROS

团队共用的 ROS 1 Catkin 基础工作空间。主要交付雷达驱动、雷达与 IMU 标定、FAST-LIO 局部建图、定位和飞控通信。原 `livox_ws` 已并入此仓，升级时保留各机体配置，勿叠加旧工作空间或复用其编译产物。

**只需要定位或自己开发控制程序时，从这里开始。** 按[定位与标定说明](docs/localization.md)安装依赖，核对[机体配置](config/vehicles/README.md)后，在机载端执行以下命令。

```bash
cd ~/uav_base_ws
source /opt/ros/noetic/setup.bash
bash build.sh localization
source devel/setup.bash
bash start_px4_LIO.sh --vehicle config/vehicles/uav_01   # 使用已配置的机体目录
```

同一套驱动可按机体切换 **MID360、MID360S、MID360L**，每次接入一台。MID360L 需链接 Livox-SDK2 1.5.0 或更新版本，见[SDK 安装与切换](docs/localization.md#使用前准备)。新机体可用 `python3 scripts/vehicle.py init config/vehicles/uav_l --model mid360l` 建档，核对 IP 并完成本机标定后再启动定位。

现有 Mid360s 若已在源码配置中核实标定和网络，可继续使用 `bash start_px4_LIO.sh`。此入口只启动 MAVROS、Livox、FAST-LIO、里程计桥接与 TF。需要观察点云时可加 `--rviz`。

| 赛事仓需要的数据 | 对接入口 |
|---|---|
| 世界系和机体系配准点云 | `/cloud_registered`、`/cloud_registered_body` |
| 原始雷达点云与飞控 IMU | `/livox/lidar`、`/mavros/imu/data_raw` |
| FAST-LIO 位姿与转发质量 | `/Odometry`、`/mavros/odometry/out`、`/localization/quality` |
| MAVROS 状态与融合输出 | `/mavros/state`、`/mavros/local_position/pose`、`/mavros/local_position/velocity_local` |

每个赛事可以独立选择控制方式，复用同一 MAVROS 实例。自研控制器直接按[对外接口契约](docs/localization.md)对接，无需安装或遵循示例的任务协议。同一 ROS 图只保留一套控制输出。使用自研控制器时，不要同时启动 `uav_ctrl`。底座无法识别任意自研节点的任务状态，赛事仓负责控制权、链路异常和退出顺序管理。

`uav_ctrl`、`uav_client`、`uav_demo` 和 `uav_sim` 是可选参考。建议每个赛事建立独立仓库，记录基础平台版本和机体标定版本。

## 目录

参见[第三方包、兼容名称与许可文件](docs/third_party.md)。

```text
~/uav_base_ws/
    src/livox_ros_driver2/     Livox 驱动
    src/FAST_LIO/              局部建图
    src/LiDAR_IMU_Init/        雷达与飞控 IMU 标定
    src/VIO/                   里程计桥接、MAVROS 配置
    src/uav_lio_common/        建图与标定的共用输出路径
    config/vehicles/           机体档案与相机、舵机配置模板
    src/uav_bringup/           通信与定位的独立启动组、飞控连接配置读取
    src/uav_client/            赛事任务客户端（C++ / Python）
    src/uav_ctrl/              控制权、目标执行和状态反馈
    src/uav_demo/              C++ / Python 五航点示例
    src/uav_sim/               PX4 SITL + Gazebo Classic
    src/uav_cam/               图像、标定、相机 TF
    src/uav_servo/             串口桥、固件、带回执的测试工具
~/competition_example_2026_ws/
    src/example_mission/
    src/example_perception/
    src/example_bringup/
```

赛事仓记录基础平台 Git 提交、ROS/PX4/MAVROS 版本、硬件和固件、外参和坐标原点、场地、模型、启动顺序、故障处置和最近验证记录。赛事任务与感知使用独立包名。不要将工作空间嵌套到另一个工作空间的 src 中。

## 构建与验证

参考环境为 Ubuntu 20.04、ROS Noetic、Python 3。完整构建先按[定位与标定文档](docs/localization.md)安装 Livox SDK2、Ceres、PCL 等依赖，按需配置 [仿真](src/uav_sim/README.md) 或 [串口桥](src/uav_servo/README.md)。

```bash
source /opt/ros/noetic/setup.bash
cd ~/uav_base_ws
rosdep install --from-paths src --ignore-src -r -y
bash build.sh full
source devel/setup.bash
# 在独立测试环境执行
bash tests/check_template.sh
bash tests/run_offline.sh
```

| 构建入口 | 包范围 | 适用场景 |
|---|---|---|
| `bash build.sh localization` | 驱动、标定、建图、桥接、公共头文件和启动组共 6 包 | 只做定位、建图或对接自研控制器 |
| `bash build.sh full` | 12 包，清除 Catkin 包白名单 | 机载部署、标定、完整回归 |
| `bash build.sh sim` | core 加 `uav_sim`、`uav_cam`、`uav_servo`、`uav_bringup` | 仿真和外设开发，免编译雷达和标定 |
| `bash build.sh core` | `uav_ctrl`、`uav_client`、`uav_demo` | 上层任务接口开发 |

精简模式只需按所选包安装依赖。例如核心模式使用 `rosdep install --from-paths src/uav_ctrl src/uav_client src/uav_demo --ignore-src -r -y`。建议一个构建目录使用一种模式。Catkin 会缓存包白名单，切回完整构建请显式运行 `bash build.sh full`，精简构建不会删除旧产物。

ROS 故障回归使用 Linux 用户、进程及网络命名空间，需提供 `unshare`、`ip`、`ss` 并允许无特权用户命名空间。每个场景独占回环网络，不连接设备。可用 `bash tests/run_ros_tests.sh authority hover_py` 选择场景。构建、安装和交付检查见 [测试说明](tests/README.md)。一键脚本使用本仓库的源码与 devel，部署到 install 时直接使用安装后的 launch。

使用通用节点的赛事仓可以在独立终端按需加载工作空间。仅通过 ROS 话题对接时无需链接底座库。

```bash
source /opt/ros/noetic/setup.bash
source ~/uav_base_ws/devel/setup.bash --extend
cd ~/competition_example_2026_ws            # 替换为实际赛事目录
catkin_make
source devel/setup.bash --extend
```

选用参考控制器时，上层可依赖 [uav_client](src/uav_client/README.md)。自行实现该示例的任务客户端时，详见 [状态和回执说明](src/uav_ctrl/README.md)。

## 可选示例与独立入口

在工作空间根目录运行。**每次只选择一种启动方式**。定位和实机平台入口不会自动解锁或发送航点。先核对机型、串口、雷达 IP、标定文件与坐标系。实机验证前请拆桨检查数据链路、模式与接管。

| 场景 | 入口 | 说明 |
|---|---|---|
| 含示例控制器的实机平台 | `bash start_physical.sh` | 启动 MAVROS、驱动、FAST-LIO、桥接、预检和控制器。等待上层任务 |
| 含示例控制器的仿真平台 | `bash start_sim.sh --headless` | 独立 Master，默认不自动切模式或解锁。仅 SITL 需要自动启动时加 `--auto-start` |
| 定位与建图 | `bash start_px4_LIO.sh` | 自研控制程序首选，不启动控制器或任务 |
| 联合标定 | `bash start_calibration.sh` | 独占设备，关闭里程计转发，详见[标定文档](docs/localization.md) |

独立任务脚本需要在另一个终端明确选择环境。仿真用 `bash start_demo.sh --sim --cpp`，脚本会选择本机 11321 端口。实机用 `bash start_demo.sh --physical --py /绝对路径/waypoints.yaml`，沿用实机 Master。脚本校验时钟、目标端口和控制器模式。手工使用 ROS 工具访问仿真需另设 `export ROS_MASTER_URI=http://127.0.0.1:11321 ROS_IP=127.0.0.1`。**示例包含水平移动和结束时的降落请求。** 任务完成后控制器为终态，下一轮需新会话。

**实机退出与故障处理**

- **平台窗口**运行 `start_physical.sh` 时，飞控上锁后按一次 Ctrl+C 即可退出。脚本会等待一条新的 `/mavros/state`，确认飞控连接正常且已上锁，随后依次停止本次启动的控制器、定位与驱动、MAVROS。无需手动执行 `rosnode kill`。
- 若飞控仍解锁、断连或状态无法核实，平台会保留控制器和通信。确认连接恢复且飞控已上锁后再按 Ctrl+C。退出检查只读取飞控状态，不会请求降落、切换模式或更改解锁状态。
- **任务窗口**按 Ctrl+C 不会停止控制器。通过 `start_px4_LIO.sh` 单独启动定位时，请先结束独立控制会话。平台不会按节点名称关闭其他窗口启动的控制器。
- 驱动、桥接、建图在运行阶段退出时，停止剩余定位进程并保持独立的 MAVROS 启动器。控制器根据实际数据时效和控制权处理。通信进程本身退出时无法依靠 ROS 确认后续飞控动作。启动预检失败时检查日志，看到控制器未确认启动时不要继续启动任务。
- 同一工作空间的实机与仿真入口有互斥锁。单独调用 roslaunch 或在别的目录运行同一份代码不受这些锁保护。
- 平台日志位于 `logs/`。控制器的 `/uav_ctrl/localization_status` 只反映 ROS 数据可用性，飞控实际接收和融合需要单独核实。

## 坐标约定

- 默认命令使用 `map`。预期原点为启动定位时的位置，预期轴向为当时的前 X、左 Y、上 Z。静态 TF 不执行起始航向对准，实际原点和方向需在每次部署后验证。后续平移、转头或切入 OFFBOARD 均不改变该坐标系。Z 是相对定位原点的坐标，不能替代独立对地测距。
- 底座负责保证 MAVROS 融合位姿与该约定一致。模板不重复广播 `map → odom → camera_init`，也不对控制坐标再次旋转。仅修改帧名不能补偿安装偏差。验证起始朝向以及已知位移后再使用。SITL 初始姿态改变时需单独核对世界轴。
- `base_link` 是随当前机体变化的 FLU。传感器数据按采样时刻转换。FAST-LIO 的 `body` 和 MAVROS 的 `base_link` 有各自的估计来源。
- 例如在 (4, 2, 0.6) 切入 OFFBOARD，默认目标 (1, 0, 1) 仍指向定位系 (1, 0, 1)。显式使用兼容模式 `takeoff` 时，按默认相对配置指向 (5, 2, 1)。

## 启动示例

```bash
bash start_sim_demo.sh --headless       # 默认 C++，省略 --headless 可使用 GUI
bash start_sim_demo.sh --headless --py  # Python，两个示例分开运行
```

仿真脚本使用独立 Master `http://127.0.0.1:11321` 和 Gazebo 端口 11355。只有仿真入口显式申请自动切换和解锁。正常结束需控制器观察到 AUTO.LAND 和随后的上锁。进程退出码 0 表示任务确认成功。

兼容旧流程时，先在另一终端运行 `bash start_px4_LIO.sh`，再运行下方控制器和任务组合脚本。若使用机体独立控制配置，传入 `--control-config=配置文件绝对路径`。**已运行 `start_physical.sh` 时请使用 `start_demo.sh`，不要再次启动控制器。** 确认该 ROS 图无第二个控制源，先在无桨条件下检查模式、定位时间、方向和手动接管。**默认示例包含五个航点，会执行水平移动。** 审核 [航点](src/uav_demo/config/waypoints.yaml) 和 [围栏](src/uav_ctrl/config/uav_ctrl.yaml) 后再选用实机入口。

```bash
bash start_physical_demo.sh           # 或附加 --py
```

- 实机只等待飞手解锁和切入 OFFBOARD。默认检查 state、融合位姿、局部速度、`/Odometry` 和 `/mavros/odometry/out`。`--skip-odom-check` 同时关闭外部里程计预检和运行时监测，只供明确不使用外部里程计的配置。不得用其绕开当前底座的定位故障。
- 实机控制器在独立会话中运行，日志在 `logs/`。任务退出、超时、Ctrl+C 均不等于降落或停机。任务心跳丢失后，定位健康且仍有控制权时取消旧目标并保持当前位置。定位异常、链路失效和接管分开处置，详见 [控制器状态表](src/uav_ctrl/README.md)。
- 仅在上述 `start_physical_demo.sh` 兼容流程中，核实飞控已上锁且无需继续处置后，可用 `rosnode kill /uav_ctrl_node` 停止独立控制器。使用 `start_physical.sh` 时直接在平台窗口按 Ctrl+C。控制器处于终态时不会再次自动起飞，下一轮使用新会话。

## 参考控制器与外设接口

飞行指令由赛事任务节点或其仲裁器统一发布，视觉节点只提供带采样时刻和坐标系的观测。串口与推理不得阻塞控制循环。所有 ROS 名称默认使用单机绝对路径。

| 模块 | 输入或服务 | 输出 |
|---|---|---|
| [uav_ctrl](src/uav_ctrl/README.md) | `cmd_pose`、`goal_heartbeat`、`cmd_vel`、`hover`、`resume`、`land` | `ready`、`state`、`arrived` 和四种目标回执，统一前缀 `/uav_ctrl/` |
| [uav_demo](src/uav_demo/README.md) | 控制器状态及回执 | 航点、心跳、降落请求 |
| [uav_cam](src/uav_cam/README.md) | 相机档案、单目标定和安装外参 | `/usb_cam/image_raw`、`/usb_cam/camera_info`，可选 `/usb_cam/image_rect` |
| [uav_servo](src/uav_servo/README.md) | `/uav_servo/command` | `/uav_servo/ack`，仅确认固件写入 |

相机可以独立运行。单独调试用 `roslaunch uav_cam camera.launch`，按机体运行用 `bash start_camera.sh --vehicle config/vehicles/uav_01`。在后一条命令末尾加 `--calibrate` 可直接采集[配套 A4 棋盘格](src/uav_cam/calibration/checkerboard_A4_9x6_25mm.pdf)并生成该机体的相机内参。使用前请阅读[建档和标定步骤](src/uav_cam/README.md)。

舵机的串口和波特率按[机体档案](config/vehicles/README.md#舵机档案)维护。旧机体通过 `python3 scripts/vehicle.py init-servo config/vehicles/uav_01` 补建。确认参数后，`bash start_servo.sh --vehicle config/vehicles/uav_01` 可单独启动串口桥。任务已管理串口时请勿重复启动。机构通道、开合角、三轴安装偏移和回执超时由各任务工作空间管理。

迁移旧任务时，注意默认坐标、时间戳、心跳、暂停恢复及舵机协议均已更新。请勿混用旧版航点节点与新版控制器。
