# uav_servo（Arduino + rosserial 舵机控制包）

本功能包提供基于 **Arduino + `rosserial_python`** 的舵机串口桥接、3 路 / 6 路单片机固件以及交互式测试脚本。上游业务节点只需向 `/arduino_ros` 发布标准 ROS 消息即可控制舵机，无需关心底层串口协议。

## 前置依赖安装

```bash
sudo apt install -y ros-noetic-rosserial-python ros-noetic-rosserial
```

## 目录结构

```text
uav_servo/
├── CMakeLists.txt
├── package.xml
├── launch/servo.launch             # 启动 rosserial_python 串口节点
├── firmware/
│   ├── servo_3ch/servo_3ch.ino     # 3 路舵机 Arduino 固件（Pin 3/5/6）
│   └── servo_6ch/servo_6ch.ino     # 6 路舵机 Arduino 固件（Pin 3/5/6/9/10/11）
└── scripts/
    ├── servo_test_3ch.py           # 3 路舵机交互测试脚本
    └── servo_test_6ch.py           # 6 路舵机交互测试脚本
```

## 话题协议

- **3 路固件** (`servo_3ch.ino`)：订阅 `/arduino_ros`（`geometry_msgs/Point`），`x/y/z` 分别对应 3 个舵机的目标角度（`0~180°`）。
- **6 路固件** (`servo_6ch.ino`)：订阅 `/arduino_ros`（`std_msgs/Int32MultiArray`），`data[0..5]` 分别对应 6 个舵机的目标角度（`0~180°`）。

## 使用方式

```bash
source devel/setup.bash

# 1. 启动串口桥接（按实际串口号调整 port）
roslaunch uav_servo servo.launch port:=/dev/ttyUSB0 baud:=57600

# 2. 新开终端运行交互测试脚本
rosrun uav_servo servo_test_3ch.py   # 3 路固件
rosrun uav_servo servo_test_6ch.py   # 6 路固件
```
