# livox_ros_driver2（MID360 / MID360S / MID360L ROS1 精简版）

本包基于官方 `livox_ros_driver2` 精简而来，提供 MID360 系列的 ROS1 配置与启动文件。MID360L 的配置和启动入口来自官方驱动 1.2.8（`2144554`），增加了本工作空间使用的 `config_file` 参数。

驱动只处理 `lidar_configs` 中配置的 IP。配置缺失、IP 无效、重复配置或 SDK 初始化失败时节点会报错退出。驱动初始化成功后仍需确认有有效的数据流，一键脚本会执行此项检查。

## 功能说明

- 通过 Livox-SDK2 连接 MID360、MID360S 或 MID360L。
- 发布自定义格式点云话题 `/livox/lidar`（`livox_ros_driver2/CustomMsg`，用于 `FAST_LIO` 和 `LiDAR_IMU_Init`）。
- 发布雷达内置 IMU 话题 `/livox/imu`（`sensor_msgs/Imu`）。

## 精简后目录结构

```text
livox_ros_driver2/
├── build.sh                               # ROS1 便捷构建脚本（支持增量编译与 --clean）
├── CMakeLists.txt                         # 仅保留 ROS1 Catkin 构建逻辑
├── package.xml                            # ROS1 包清单
├── cmake/version.cmake                    # 驱动版本号定义
├── config/
│   ├── MID360_config.json                 # Mid360 网络与雷达 IP 配置文件
│   ├── MID360s_config.json                # Mid360s 网络与雷达 IP 配置文件
│   ├── MID360l_config.json                # Mid360L 网络与雷达 IP 配置文件
│   └── display_point_cloud_ROS1.rviz      # RViz 点云可视化配置
├── launch_ROS1/
│   ├── msg_MID360.launch                  # Mid360 CustomMsg 点云发布
│   ├── msg_MID360s.launch                 # Mid360s CustomMsg 点云发布
│   ├── msg_MID360l.launch                 # Mid360L CustomMsg 点云发布
│   ├── rviz_MID360.launch                 # Mid360 PointCloud2 + RViz 测试
│   ├── rviz_MID360s.launch                # Mid360s PointCloud2 + RViz 测试
│   └── rviz_MID360l.launch                # Mid360L PointCloud2 + RViz 测试
├── msg/
│   ├── CustomMsg.msg
│   └── CustomPoint.msg
├── 3rdparty/rapidjson/                    # JSON 配置解析头文件库
└── src/                                   # 驱动核心源码
```

## 依赖与配置

1. 按[定位文档](../../docs/localization.md#使用前准备)安装 SDK。MID360L 要求实际链接的 Livox-SDK2 至少为 1.5.0，建议用 1.5.2 构建三款通用的驱动。
2. 按[型号对照表](../../config/vehicles/README.md)选择网络配置，核对主机网口 IP 和 `lidar_configs[0].ip`。MID360L 的 JSON 键为 `Mid360l`，末尾为小写字母 `l`。
3. 官方驱动 1.2.8 发布的点云中，MID360 和 MID360S 的 `line` 取值为 0 到 3，MID360L 的 `line` 均为 0。当前 FAST-LIO 和标定程序的 `scan_line=4` 接受这两种编码。更换雷达后重新标定外参与时间偏移。

## 编译与单独测试

```bash
# 在工作空间根目录编译
catkin_make
# 或
bash src/livox_ros_driver2/build.sh

# 单独启动一种驱动（CustomMsg 模式）
source devel/setup.bash
roslaunch livox_ros_driver2 msg_MID360s.launch
roslaunch livox_ros_driver2 msg_MID360.launch
roslaunch livox_ros_driver2 msg_MID360l.launch config_file:="$PWD/config/vehicles/uav_l/lidar.json"

# 桌面环境下单独查看点云
roslaunch livox_ros_driver2 rviz_MID360s.launch
roslaunch livox_ros_driver2 rviz_MID360.launch
roslaunch livox_ros_driver2 rviz_MID360l.launch config_file:="$PWD/config/vehicles/uav_l/lidar.json"
```

`rviz_*.launch` 单独发布 PointCloud2 用于查看点云。标定或定位时使用工作空间入口，需要图形界面可加 `--rviz`。不要同时启动两个驱动实例。
