# 第三方包和兼容名称

交接时记录所用提交、ROS 发行版、PX4、MAVROS 和 Livox SDK2 版本。以下表格列出本仓能直接核对的文件。保留各文件原始版权与许可说明，清单不替代上游原文。

| 源码目录 | ROS 包名 | 许可文件与备注 |
|---|---|---|
| `src/FAST_LIO` | `fast_lio` | [GPL v2 文本](../src/FAST_LIO/LICENSE) 和 [laserMapping.cpp 的 BSD 三条款声明](../src/FAST_LIO/src/laserMapping.cpp) |
| `src/LiDAR_IMU_Init` | `lidar_imu_init` | [GPL v2 文本](../src/LiDAR_IMU_Init/LICENSE) 和 [laserMapping.cpp 的 BSD 三条款声明](../src/LiDAR_IMU_Init/src/laserMapping.cpp) |
| `src/VIO` | `px4_realsense_bridge` | [Apache 2.0 文本](../src/VIO/LICENSE.txt)，保留旧包名供旧 launch 引用，当前接入 FAST-LIO |
| `src/livox_ros_driver2` | `livox_ros_driver2` | [驱动许可及覆盖范围](../src/livox_ros_driver2/LICENSE.txt) 和 [RapidJSON 说明](../src/livox_ros_driver2/3rdparty/rapidjson/license.txt) |

定位层的通用启动入口由 `uav_bringup` 提供。赛事程序使用 ROS 话题和 TF 时不必依赖上述源码目录结构。发布前还应核对外部 SDK、依赖和随附文件的原始许可与版本。
