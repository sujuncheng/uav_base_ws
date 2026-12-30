# uav_servo · rosserial 串口与固件

两种板端程序均使用同一协议。**与原来的 /arduino_ros 不兼容**，使用前配套更新固件及任务发布者。3 路对应引脚 3、5、6，6 路增加 9、10、11。选择实际硬件对应的版本。

| 话题 | 类型 | 含义 |
|---|---|---|
| `/uav_servo/command` | std_msgs/Int32MultiArray | 空 layout，data 为 [ID, 通道 0 角度, …]，正整数 ID，必须一次写入全部 3 或 6 路 |
| `/uav_servo/ack` | std_msgs/Int32 | 回传已写入 Servo 驱动的命令 ID，不代表机械到位 |

固件拒绝非法 ID、通道数或 0–180 度范围以外的值。同一 ID 紧邻重复时只对内容完全一致的命令重发确认。仅记忆最近一次命令，设备重启后清空。启动时各通道写入 90 度，通信中断时保持最后输出。任务必须核对实际机构的安全初始值和每通道允许范围。机械到位确认需要额外传感器。

## 按机体调用

[机体建档](../../config/vehicles/README.md#舵机档案)后，只编辑 `config/vehicles/<机体>/servo/servo.yaml`。单独调试前先拆桨、卸载载荷并固定机构，确认没有任务在使用同一串口。开启串口可能触发板端复位和默认 90° 输出。

```bash
cd ~/uav_base_ws
python3 scripts/vehicle.py servo config/vehicles/uav_01
bash start_servo.sh --vehicle config/vehicles/uav_01
```

`start_servo.sh` 先检查完整配置，再调用 `roslaunch uav_servo servo.launch vehicle:=<机体目录>`。指定机体后，串口和波特率由该档案决定。任务程序可在加载底座环境后复用同一读取函数，调用时不连接设备。

```python
from uav_servo.configuration import load_servo_config

servo = load_servo_config("~/uav_base_ws/config/vehicles/uav_01")
print(servo["port"], servo["channel"], servo["position_flu_m"])
```

## 仿真档案

[config/simulation.yaml](config/simulation.yaml) 只供上层 SITL 使用，与各机体档案隔离。用 `validate_servo(config, simulated=True)` 检查。仿真端口必须为 `simulated`，实机读取函数会拒绝该值。仿真示例用 3 路、0 号通道和 145° 打开角，不代表实机机构的方向和限位。

## 独立串口测试

不指定机体目录时，原有的 `port`、`baud` 参数仍然可用。

```bash
sudo apt install ros-noetic-rosserial-python ros-noetic-rosserial-arduino
# 通过 rosserial_arduino/make_libraries.py 生成与 Noetic 配套的 ros_lib
# 生成时使用单独的库目录，工具会重建其中的 ros_lib
roslaunch uav_servo servo.launch port:=/dev/ttyUSB0 baud:=57600
# 另一个终端按路数运行其中一个工具
rosrun uav_servo servo_test_3ch.py
# rosrun uav_servo servo_test_6ch.py
```

测试工具用空格分隔各通道角度。未连接时拒绝发送，1 秒内未收到对应 ID 时报告结果未知，不自动重试。每次只保留一个待确认请求。固件用 Arduino Uno 及 rosserial 0.9.2 做过编译检查，实际设备需另行验证。
