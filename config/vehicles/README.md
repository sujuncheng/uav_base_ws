# 机体配置

按机体建档。一架机体可以供多个赛事使用。创建命令拒绝覆盖已有目录，配置和标定数据默认被 Git 忽略，交接时请单独归档。

```bash
cd ~/uav_base_ws
python3 scripts/vehicle.py init config/vehicles/uav_01 --model mid360s
# 另一种型号选择 --model mid360
```

| 文件 | 内容 |
|---|---|
| `vehicle.yaml` | 型号、飞控串口、标定日期，命令行 `--fcu` 优先 |
| `lidar.json` | 该型号 SDK 的网络与设备配置，请核对地址 |
| `mavros.yaml` | 通信与坐标配置 |
| `calibration.yaml` | 标定流程输入 |
| `mapping.yaml` | 建图参数、实测外参与时间偏移 |
| `control.yaml` | 仅参考控制器使用，省略时读取工作空间默认配置 |

先核对硬件与网络。新目录的旋转、平移、时间偏移刻意留空。使用已核实的本机标定或按[标定说明](../../docs/localization.md)完成采集。将精标定值写入本机 `mapping.yaml`，并在 `vehicle.yaml` 记录日期。标定结果不会自动套用到建图配置。

```bash
bash start_calibration.sh --vehicle config/vehicles/uav_01
# 完成标定、退出并填好配置后，先离线检查
python3 scripts/vehicle.py lio config/vehicles/uav_01
bash start_px4_LIO.sh --vehicle config/vehicles/uav_01
```

`--vehicle` 接受目录绝对路径或相对工作空间根目录的路径。机体数据默认保存至该目录的 `data/fast_lio/` 和 `data/lidar_imu_init/`，包括 `data/lidar_imu_init/result/Initialization_result.txt`。显式设置 `UAV_DATA_DIR` 时优先使用该值，请确保不同机体不会写入同一路径。

`start_physical.sh --vehicle ...` 可加载同一配置和可选控制器。已有 Mid360s 源码配置保持兼容。使用 Mid360 时可单独传 `--mid360 --mapping-config /绝对路径/mapping.yaml`，按该型号的源码网络配置启动。不要把另一架机体的标定值当作本机实测值。
