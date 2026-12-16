# uav_servo · rosserial 串口与固件

两种板端程序均使用同一协议。**与原来的 /arduino_ros 不兼容**，使用前配套更新固件及任务发布者。3 路对应引脚 3、5、6，6 路增加 9、10、11。选择实际硬件对应的版本。

| 话题 | 类型 | 含义 |
|---|---|---|
| `/uav_servo/command` | std_msgs/Int32MultiArray | 空 layout，data 为 [ID, 通道 0 角度, …]，正整数 ID，必须一次写入全部 3 或 6 路 |
| `/uav_servo/ack` | std_msgs/Int32 | 回传已写入 Servo 驱动的命令 ID，不代表机械到位 |

固件拒绝非法 ID、通道数或 0–180 度范围以外的值。同一 ID 紧邻重复时只对内容完全一致的命令重发确认。仅记忆最近一次命令，设备重启后清空。启动时各通道写入 90 度，通信中断时保持最后输出。任务必须核对实际机构的安全初始值和每通道允许范围。机械到位确认需要额外传感器。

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
