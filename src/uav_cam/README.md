# uav_cam（参数化 USB/OpenCV 相机图像发布包）

本功能包通过 OpenCV 采集相机图像并发布为标准 ROS `sensor_msgs/Image`（`bgr8` 编码），已修复无图形化 SSH 环境下的兼容问题，所有硬件参数均支持通过 launch 参数配置。

## 目录结构

```text
uav_cam/
├── CMakeLists.txt
├── package.xml
├── launch/camera.launch         # 参数化启动文件
└── scripts/camera_publisher.py  # 图像采集发布节点
```

## 参数说明

| 参数 | 默认值 | 说明 |
| :--- | :--- | :--- |
| `device_id` | `0` | 相机设备索引（如 `0`）或路径（如 `/dev/video0`） |
| `image_topic` | `/usb_cam/image_raw` | 发布的图像话题名 |
| `frame_id` | `camera_link` | 图像消息的坐标系标识 |
| `width` / `height` | `640` / `480` | 采集分辨率 |
| `fps` | `30` | 发布帧率 (Hz) |

## 使用方式

```bash
source devel/setup.bash
roslaunch uav_cam camera.launch
# 指定设备与分辨率
roslaunch uav_cam camera.launch device_id:=/dev/video2 width:=1280 height:=720 fps:=30
```
