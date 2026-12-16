# uav_cam · 相机与标定

```bash
roslaunch uav_cam camera.launch device_id:=0 width:=640 height:=480 fps:=30
```

- `device_id` 支持索引和设备路径。读取失败会重新打开设备。图像队列长度为 1，尽量避免旧图像积压。
- `image_topic` 默认 `/usb_cam/image_raw`，bgr8。`info_topic` 默认 `/usb_cam/camera_info`。两者共享时间戳和光学帧。OpenCV 没有提供硬件采样时刻，使用 read 返回时刻，精确同步需另外验证采集延迟。
- `calibration_file` 可指定 ROS 相机标定 YAML，要求 image_width、image_height、distortion_model 以及 camera_matrix、distortion_coefficients、rectification_matrix、projection_matrix 的 data。没有标定时 K[0] 为 0。实际图像分辨率与标定不符时拒绝发布。
- `frame_id` 默认 `camera_optical_frame`，轴为右、下、前。若外部已发布相机 TF，保留 `mount_xyz_q` 为空。仅在填写实测的 `x y z qx qy qz qw` 后发布 `base_link → camera_link → camera_optical_frame`，平移单位米。第一段由测量给出，第二段将相机 FLU 轴转换为光学轴。不要重复发布相同 TF。

赛事仓负责相机标定文件、安装外参、识别模型和观测时效策略。
