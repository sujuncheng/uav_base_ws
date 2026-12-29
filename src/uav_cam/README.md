# uav_cam · 相机与标定

```bash
# 默认 640×480，设备索引为 0
roslaunch uav_cam camera.launch

# 1080p MJPG 相机，向设备请求 30 fps，ROS 最多发布 20 Hz
roslaunch uav_cam camera.launch device_id:=/dev/video0 width:=1920 height:=1080 capture_fps:=30 fps:=20

# 同一采集模式，临时固定为 30 毫秒曝光
roslaunch uav_cam camera.launch width:=1920 height:=1080 capture_fps:=30 fps:=20 exposure_ms:=30
```

## 采集与发布

- `device_id` 支持索引和设备路径。Linux 下数字索引、`/dev/video0` 和 `/dev/v4l/by-id/...` 路径直接使用 V4L2。节点请求两个采集缓冲，ROS 图像队列长度为 1。读帧失败时会重连。
- `fourcc` 默认为 `MJPG`。如设备只支持其他格式，可指定 `fourcc:=YUYV` 等驱动列出的格式。启动日志显示实际后端、驱动报告的格式和帧率，以及首帧尺寸。
- `capture_fps` 是请求的相机帧率，`fps` 是 ROS 发布频率上限。launch 两项默认均为 30。驱动报告的帧率可能高于实际出帧频率，自动曝光在弱光下会延长曝光时间，节点不会重复发布同一帧来补足频率。
- `exposure_ms:=0` 为默认值，保留相机原有的曝光设置。相机原本处于自动曝光时会继续自动调节。指定正数时，节点使用 V4L2 手动曝光，单位为毫秒，按 0.1 毫秒取整。只在设备支持时使用。固定曝光可能造成画面过暗或过亮，正常退出时节点会尝试恢复原值与模式。

## 验证

启动前可用 `v4l2-ctl -d /dev/video0 --list-formats-ext` 查看支持的模式，该命令由 `v4l-utils` 提供。启动后在同机另一个已加载工作空间的终端检查实际发布情况。

```bash
rostopic hz /usb_cam/image_raw
# Ctrl+C 结束统计后查看单条相机信息
rostopic echo -n 1 /usb_cam/camera_info
```

## 话题、标定与 TF

- `image_topic` 默认 `/usb_cam/image_raw`，bgr8。`info_topic` 默认 `/usb_cam/camera_info`。两者共享时间戳和光学帧。OpenCV 没有提供硬件采样时刻，使用 read 返回时刻，精确同步需另外验证采集延迟。
- `calibration_file` 可指定 ROS 相机标定 YAML，要求 image_width、image_height、distortion_model 以及 camera_matrix、distortion_coefficients、rectification_matrix、projection_matrix 的 data。没有标定时 K[0] 为 0。实际图像分辨率与标定不符时拒绝发布。
- `frame_id` 默认 `camera_optical_frame`，轴为右、下、前。若外部已发布相机 TF，保留 `mount_xyz_q` 为空。仅在填写实测的 `x y z qx qy qz qw` 后发布 `base_link → camera_link → camera_optical_frame`，平移单位米。第一段由测量给出，第二段将相机 FLU 轴转换为光学轴。不要重复发布相同 TF。

赛事仓负责相机标定文件、安装外参、识别模型和观测时效策略。
