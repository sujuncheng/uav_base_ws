# uav_base_ws · ROS 1 无人机开发模板

本仓库只维护团队通用的接口、硬件适配、仿真、航点示例和回归测试。**每个赛事独立工作空间、独立 Git 仓库、独立版本。** 赛事的任务流程、模型、航线、比赛场地和硬件参数由赛事仓维护。

## 工作空间与交接

| 工作空间 | 职责 | 维护方式 |
|---|---|---|
| `livox_ws` | 雷达驱动、标定、FAST-LIO、桥接、MAVROS | 实机定位及通信底座，单独启动 |
| `uav_base_ws` | 通用工具、标准 ROS 接口、示例和测试 | 团队维护，独立发布版本 |
| `competition_<赛事>_<年份>_ws` | 识别、任务编排、控制策略、外设动作及赛事配置 | 每个赛事独立维护，按需选用模板 |

```text
~/livox_ws/
~/uav_base_ws/
    src/uav_ctrl/      控制权、目标执行和状态反馈
    src/uav_demo/      C++ / Python 五航点示例
    src/uav_sim/       PX4 SITL + Gazebo Classic
    src/uav_cam/       图像、标定、相机 TF
    src/uav_servo/     串口桥、固件、带回执的测试工具
~/competition_example_2026_ws/    仅展示目录关系
    src/example_mission/
    src/example_perception/
    src/example_bringup/
```

**复用方式** 可以从 `uav_demo` 复制一个已改名的包到赛事仓，或自行设计。复制时同步修改目录、package.xml、CMake 项目名、launch 内包名和节点名，避免工作空间叠加后出现同名包。选用通用能力时固定模板版本，编译赛事仓前加载依赖。自研控制器可以直接使用底座 MAVROS 接口，此时不要同时启动 `uav_ctrl`。不要把多个工作空间嵌套到同一 `src` 目录。

每次交接记录底座与模板的 Git 提交、ROS/PX4/MAVROS 版本、硬件和固件、外参和坐标原点、模型来源、参数文件、启动顺序、故障处置以及最近一次仿真测试结果。建议在赛事仓保存锁定版本的依赖清单，并将可以跨项目复用且有测试的修复单独回馈模板。

## 构建与验证

参考环境为 Ubuntu 20.04、ROS Noetic、Python 3。先单独编译模板，按需配置 [仿真](src/uav_sim/README.md) 或 [串口桥](src/uav_servo/README.md)。

```bash
source /opt/ros/noetic/setup.bash
cd ~/uav_base_ws
rosdep install --from-paths src --ignore-src -r -y
catkin_make
source devel/setup.bash
catkin_make run_tests_uav_ctrl
catkin_test_results build/test_results
bash tests/run_ros_tests.sh
```

ROS 故障回归使用 Linux 用户、进程及网络命名空间，需提供 `unshare`、`ip`、`ss` 并允许无特权用户命名空间。每个场景独占回环网络，不连接设备。可用 `bash tests/run_ros_tests.sh authority hover_py` 选择场景。构建、安装和交付检查见 [测试说明](tests/README.md)。一键脚本使用本仓库的源码与 devel，部署到 install 时直接使用安装后的 launch。

使用通用节点的赛事仓可以在独立终端按需加载工作空间。仅通过 ROS 话题对接时无需链接底座库。

```bash
source /opt/ros/noetic/setup.bash
source ~/livox_ws/devel/setup.bash --extend  # 实机且需要底座环境时
source ~/uav_base_ws/devel/setup.bash --extend
cd ~/competition_example_2026_ws            # 替换为实际赛事目录
catkin_make
source devel/setup.bash --extend
```

## 坐标约定

- 默认命令使用 `map`。原点为启动定位时的无人机位置，轴沿当时的**前 X、左 Y、上 Z**。后续平移、转头或切入 OFFBOARD 均不改变该坐标系。Z 是相对定位原点的坐标，不能替代独立对地测距。
- 底座负责保证 MAVROS 融合位姿与该约定一致。模板不重复广播 `map → odom → camera_init`，也不对控制坐标再次旋转。仅修改帧名不能补偿安装偏差。验证起始朝向以及已知位移后再使用。SITL 初始姿态改变时需单独核对世界轴。
- `base_link` 是随当前机体变化的 FLU。传感器数据按采样时刻转换。FAST-LIO 的 `body` 和 MAVROS 的 `base_link` 有各自的估计来源。
- 例如在 (4, 2, 0.6) 切入 OFFBOARD，默认目标 (1, 0, 1) 仍指向定位系 (1, 0, 1)。显式使用兼容模式 `takeoff` 时，按默认相对配置指向 (5, 2, 1)。

## 启动示例

```bash
bash start_sim_demo.sh --headless       # 默认 C++，省略 --headless 可使用 GUI
bash start_sim_demo.sh --headless --py  # Python，两个示例分开运行
```

仿真脚本使用独立 Master `http://127.0.0.1:11321` 和 Gazebo 端口 11355。只有仿真入口显式申请自动切换和解锁。正常结束需控制器观察到 AUTO.LAND 和随后的上锁。进程退出码 0 表示任务确认成功。

实机由另一终端启动 `livox_ws/start_px4_LIO.sh`。确认该 ROS 图无第二个控制源，先在无桨条件下检查模式、定位时间、方向和手动接管。**默认示例包含五个航点，会执行水平移动。** 审核 [航点](src/uav_demo/config/waypoints.yaml) 和 [围栏](src/uav_ctrl/config/uav_ctrl.yaml) 后再选用实机入口。

```bash
bash start_physical_demo.sh           # 或附加 --py
```

- 实机只等待飞手解锁和切入 OFFBOARD。默认检查 state、融合位姿、局部速度和 `/Odometry`。`--skip-odom-check` 同时关闭外部里程计预检和运行时监测，只供明确不使用外部里程计的配置。不得用其绕开当前底座的定位故障。
- 实机控制器在独立会话中运行，日志在 `logs/`。任务退出、超时、Ctrl+C 均不等于降落或停机。任务心跳丢失后，定位健康且仍有控制权时取消旧目标并保持当前位置。定位异常、链路失效和接管分开处置，详见 [控制器状态表](src/uav_ctrl/README.md)。
- 经核实飞控已上锁且无需继续处置后，可用 `rosnode kill /uav_ctrl_node` 停止该会话。控制器处于终态时不会再次自动起飞。下一轮使用新会话。赛事系统可以独立管理控制器和任务节点，不必调用这两个示例脚本。

## 团队接口

飞行指令由赛事任务节点或其仲裁器统一发布，视觉节点只提供带采样时刻和坐标系的观测。串口与推理不得阻塞控制循环。所有 ROS 名称默认使用单机绝对路径。

| 模块 | 输入或服务 | 输出 |
|---|---|---|
| [uav_ctrl](src/uav_ctrl/README.md) | `cmd_pose`、`goal_heartbeat`、`cmd_vel`、`hover`、`resume`、`land` | `ready`、`state`、`arrived` 和四种目标回执，统一前缀 `/uav_ctrl/` |
| [uav_demo](src/uav_demo/README.md) | 控制器状态及回执 | 航点、心跳、降落请求 |
| [uav_cam](src/uav_cam/README.md) | OpenCV 采集设备、可选标定及外参 | `/usb_cam/image_raw`、`/usb_cam/camera_info` |
| [uav_servo](src/uav_servo/README.md) | `/uav_servo/command` | `/uav_servo/ack`，仅确认固件写入 |

迁移旧任务时，注意默认坐标、时间戳、心跳、暂停恢复及舵机协议均已更新。请勿混用旧版航点节点与新版控制器。
