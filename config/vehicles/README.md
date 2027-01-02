# 机体配置

按机体建档。一架机体可以供多个赛事使用。创建命令拒绝覆盖已有目录，配置和标定数据默认被 Git 忽略，交接时请单独归档。

```bash
cd ~/uav_base_ws
python3 scripts/vehicle.py init config/vehicles/uav_01 --model mid360s
# MID360L 使用独立目录，MID360 用 --model mid360
python3 scripts/vehicle.py init config/vehicles/uav_l --model mid360l
```

每个档案只选一种型号。`--vehicle` 根据 `vehicle.yaml` 自动选择驱动，显式指定型号时两者必须一致。SDK 的型号键区分大小写，MID360L 的文件名和键末尾均为小写字母 `l`。

| 设备 | `--model` | `lidar.json` 顶层键 | 驱动配置模板 |
|---|---|---|---|
| MID360 | `mid360` | `MID360` | `MID360_config.json` |
| MID360S | `mid360s` | `Mid360s` | `MID360s_config.json` |
| MID360L | `mid360l` | `Mid360l` | `MID360l_config.json` |

MID360L 需要 [Livox-SDK2 ≥ 1.5.0](../../docs/localization.md#使用前准备)。请将档案 `lidar.json` 中的 `Mid360l.host_net_info[0].host_ip` 改成主机网口地址，将 `lidar_configs[0].ip` 改成雷达实际地址。模板中的 `192.168.1.5` 与 `192.168.1.12` 仅为示例。

| 文件 | 内容 |
|---|---|
| `vehicle.yaml` | 型号、飞控串口、标定日期，命令行 `--fcu` 优先 |
| `lidar.json` | 该型号 SDK 的网络与设备配置，请核对地址 |
| `mavros.yaml` | `target_system_id`、通信与坐标配置 |
| `calibration.yaml` | 雷达和 IMU 联合标定输入 |
| `mapping.yaml` | 建图参数、实测外参与时间偏移 |
| `control.yaml` | 仅参考控制器使用，省略时读取工作空间默认配置 |
| `servo/servo.yaml` | 仅串口设备路径 `port` 和波特率 `baud` |
| `camera/camera.yaml` | 摄像头、采集和发布频率、曝光、话题、坐标系、棋盘参数 |
| `camera/intrinsics.yaml` | 本机相机内参与畸变，由相机标定脚本成功后生成 |
| `camera/extrinsics.yaml` | 相机在机体上的实测安装位姿，留空时不发布相机 TF |

先核对硬件与网络。新目录的旋转、平移、时间偏移刻意留空。使用已核实的本机标定或按[标定说明](../../docs/localization.md)完成采集。将精标定值写入本机 `mapping.yaml`，并在 `vehicle.yaml` 记录日期。标定结果不会自动套用到建图配置。

```bash
bash start_calibration.sh --vehicle config/vehicles/uav_01
# 完成标定、退出并填好配置后，先离线检查
python3 scripts/vehicle.py lio config/vehicles/uav_01
bash start_px4_LIO.sh --vehicle config/vehicles/uav_01
```

`--vehicle` 接受目录绝对路径或相对工作空间根目录的路径。机体数据默认保存至该目录的 `data/fast_lio/` 和 `data/lidar_imu_init/`，包括 `data/lidar_imu_init/result/Initialization_result.txt`。显式设置 `UAV_DATA_DIR` 时优先使用该值，请确保不同机体不会写入同一路径。

`start_physical.sh --vehicle ...` 可加载同一配置和可选控制器。已有 Mid360s 源码配置保持兼容。不使用档案时，Mid360 和 Mid360L 需分别传 `--mid360` 或 `--mid360l`，并在建图时加 `--mapping-config /绝对路径/mapping.yaml`。此时驱动使用源码中的网络配置。换雷达或改变安装位置后请重新标定。

## 飞控连接

`vehicle.yaml` 的 `fcu_url` 指定飞控串口和波特率，`mavros.yaml` 的 `target_system_id` 对应本机 PX4 的 `MAV_SYS_ID`。新建档案默认写入 `1`。旧档案兼容写在 `vehicle.yaml` 的系统 ID，两处都没写时沿用原启动值 `1`。多机部署请逐机核对，任务机号不会改变飞控 ID。两处配置冲突会中止启动。

`start_px4_LIO.sh`、`start_physical.sh` 和标定脚本均将档案中的 ID 传给 `uav_bringup/communication.launch` 的 `tgt_system`。任务包可以用 `uav_bringup.profile.flight_connection(vehicle, mavros)` 解析两个 YAML 字典。`python3 scripts/vehicle.py lio <目录> --with-system-id` 在校验通过后依次输出型号、连接地址和系统 ID，省略该选项仍输出原有两行。

## 舵机档案

新建机体时自动复制[舵机模板](servo.yaml)。已有机体只补建缺少的 `servo/`，不会修改相机、雷达、控制器和飞控配置。无需使用舵机的任务仍可单独启动定位。

```bash
cd ~/uav_base_ws
# 仅旧机体尚无 servo/ 时执行
python3 scripts/vehicle.py init-servo config/vehicles/uav_01
# 填好 servo/servo.yaml 后离线核对，不连接设备
python3 scripts/vehicle.py servo config/vehicles/uav_01
```

机体舵机档案只允许 `port` 和 `baud`。任务在自己的工作空间管理使用哪些通道、各路空闲角、开合角、机构相对飞控的三轴偏移和动作时序。相同机体更换任务时无需改动串口档案。

迁移旧档案时先把 `channel`、`idle_deg`、`closed_deg`、`open_deg`、`position_flu_m` 和 `ack_timeout_s` 等字段转存到对应的任务配置，再从机体舵机档案中移除。只保留实际使用的端口和波特率。串口打开可能引发控制板复位。详见[舵机串口与固件](../../src/uav_servo/README.md)。

## 相机档案

新建机体时会复制[相机模板](camera.yaml)，默认 1920×1080、MJPG、采集 30 fps、发布上限 20 Hz，保留设备曝光模式。之后只编辑该机体的 `camera/`。旧档案用 `init-camera` 补齐，已存在的目录不会被覆盖。定位和飞控入口保持独立，无摄像头也可使用。

```bash
# 仅已有且尚无 camera 目录的机体需要运行
python3 scripts/vehicle.py init-camera config/vehicles/uav_01

# 停止相机发布节点后再标定。图形桌面可加 --preview
bash start_camera.sh --vehicle config/vehicles/uav_01 --calibrate

# 成功后自动读取该机体的内参
bash start_camera.sh --vehicle config/vehicles/uav_01
```

使用[配套 A4 棋盘格](../../src/uav_cam/calibration/checkerboard_A4_9x6_25mm.pdf)，按实际大小打印。详见[相机标定和安装外参](../../src/uav_cam/README.md)。单独执行 `roslaunch uav_cam camera.launch` 时使用包内配置。
