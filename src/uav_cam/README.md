# uav_cam · 相机采集与单目标定

## 选择运行配置

在工作空间根目录执行。首次更新本包后先运行 `catkin_make -j8 --pkg uav_cam`，再加载 `source devel/setup.bash`。下面各条启动命令单独使用。

```bash
# 单独调试，读取 uav_cam/config/camera.yaml
roslaunch uav_cam camera.launch

# 临时切换到 1080p，向设备请求 30 fps，ROS 最多发布 20 Hz
roslaunch uav_cam camera.launch device_id:=/dev/video0 width:=1920 height:=1080 capture_fps:=30 fps:=20

# 交付和联调，使用本机档案。将 uav_01 替换为实际目录名
bash start_camera.sh --vehicle config/vehicles/uav_01

# 同一档案，临时固定为 30 毫秒曝光
bash start_camera.sh --vehicle config/vehicles/uav_01 exposure_ms:=30

# 仅预览原图，忽略内外参、关闭 TF 和矫正图。可以临时更改分辨率
bash start_camera.sh --vehicle config/vehicles/uav_01 raw_only:=true width:=1280 height:=720
```

`start_camera.sh` 只启动相机，自动加载本工作空间的 `devel/setup.bash`。直接使用 roslaunch 也可以传 `vehicle:="$PWD/config/vehicles/uav_01"`，或用 `config_file:=/绝对路径/camera.yaml` 指定单个配置。命令行参数只覆盖本次启动。机体相机目录与包内调试目录各自独立，互不回退。

新建机体档案会自动生成 `camera/`。已有机体只需补一次，已有相机目录会受到保护。

```bash
python3 scripts/vehicle.py init-camera config/vehicles/uav_01
```

| `camera/` 下的文件 | 用途 |
|---|---|
| `camera.yaml` | 设备、采集模式、ROS 话题、坐标系、标定文件路径和棋盘参数 |
| `intrinsics.yaml` | 标定成功后生成，包含分辨率、相机矩阵、畸变、矫正、投影和误差记录 |
| `extrinsics.yaml` | 手动填写相机在机体上的安装位姿，默认留空 |

`calibration_file` 和 `extrinsics_file` 默认为 `auto`，分别查找当前 `camera.yaml` 旁边的 `intrinsics.yaml` 和 `extrinsics.yaml`。可改为绝对路径或相对当前配置文件的路径。显式指定的文件必须存在，填 `""` 可禁用对应文件。没有内参时发布原图和 `K[0] == 0` 的相机信息。实际图像尺寸与已加载内参不符时停止发布。

## 供上层工作空间使用

上层项目只保存机体目录引用，在 launch 中将完整目录传给 `uav_cam/camera.launch` 的 `vehicle` 参数。由相机节点读取设备设置、标定和安装位姿。识别节点订阅同一档案中指定的原图和 `CameraInfo`，使用图像时刻的 TF。只启动一份相机发布节点。

离线程序可直接导入底座的 Python 模块，无需 ROS Master。下面的例子在底座根目录执行，仅检查文件，不连接相机。

```bash
source devel/setup.bash
python3 - <<'PY'
from uav_cam.configuration import camera_file, load_camera_config, mount_pose, read_intrinsics
cfg = load_camera_config("config/vehicles/uav_01/camera/camera.yaml")
path = camera_file(cfg, "calibration_file", "intrinsics.yaml")
if not path:
    raise SystemExit("当前机体未加载内参")
info = read_intrinsics(path)
print(path, info["width"], info["height"], info["K"], info["D"])
print("base_link -> camera_link", mount_pose(cfg))
PY
```

`mount_pose` 在未启用 TF 或尚未提供安装位姿时返回 `None`。四元数全零会报错。标定棋盘只确定内参，安装方向和位移须另行核实。使用 `raw_only:=true` 时 `CameraInfo.K[0]` 为零。如只需检验内参且暂未完成安装测量，可用 `publish_tf:=false` 单独关闭 TF。

## 用 A4 棋盘格标定内参

1. 下载[配套矢量 PDF](calibration/checkerboard_A4_9x6_25mm.pdf)，用 A4 横向、实际大小 **100%** 打印，关闭适应纸张。检查页脚两端刻线相距 **100 mm**。图案为 10×7 个方格、**9×6 个内角点**，单格 **25 mm**。纸张贴平在硬板上。若横纵缩放不一致，请重新打印。
2. 在 `camera.yaml` 选定最终使用的分辨率和设备，固定镜头焦距和对焦。关闭占用该设备的发布节点。标定脚本直接采集原图，无需启动 ROS Master。
3. 执行下面的标定命令。保持整块棋盘可见，先正对相机，再向上下和左右倾斜，改变距离，让角点覆盖图像中央、四边和四角。每次移动后停稳约一秒，等计数增加再移到下一处。默认收集 20 个不同视角。
4. 每次求解后，终端按采集编号显示各视角的重投影 RMS。总误差超限时，程序移除本轮误差最大的一个视角，保留其余视角。按提示补拍一个新视角，程序会重新求解。补拍期间请保持程序运行。
5. 成功后重新启动相机。检查启动日志中的内参路径，再查看 `CameraInfo` 的分辨率、`K`、`D` 和 `P`。换镜头、焦距、裁切模式或分辨率后重新标定。

```bash
# 在有图形桌面的终端运行。纯 SSH 去掉 --preview 即可
bash start_camera.sh --vehicle config/vehicles/uav_01 --calibrate --preview

# 标定成功后用同一档案启动，按需开启去畸变图像
bash start_camera.sh --vehicle config/vehicles/uav_01 publish_rectified:=true

# 在另一个已加载工作空间的终端验证
rostopic hz /usb_cam/image_raw
rostopic echo -n 1 /usb_cam/camera_info
rqt_image_view /usb_cam/image_rect
```

也可单独运行标定脚本。下面的命令分别演示离线读取原始照片和按包内默认配置进行实时采集。

```bash
rosrun uav_cam calibrate_camera.py --vehicle config/vehicles/uav_01 --images "$HOME/camera_views"
rosrun uav_cam calibrate_camera.py --preview
```

- 预览显示 `Hold still` 时请保持静止，绿色进度条走满会自动计数。需连续检测到至少 4 帧，持续至少 0.6 秒。1080p 下要求角点相对起始帧的均方根位移不超过 4 像素。移动过大或角点丢失会重新计时。`Move / tilt board` 提示需要换位置或倾角。
- 终端中的 `#` 是采集编号，补拍会分配新编号。最终内参文件的 `calibration.sample_ids` 与 `per_view_rms_px` 一一对应。实时模式仅在内存保留角点，不保存照片。按 Q、Esc 或 Ctrl+C 退出后需重新采集。
- `--images DIR` 按文件名顺序读取目录中的 PNG、JPEG、BMP、TIFF 原图，尺寸必须和配置一致。离线模式跳过停稳计时，补拍自动使用目录中后续符合要求的照片。
- `checkerboard.columns/rows` 是内角点列数和行数。`--square-mm` 可按单格实测边长覆盖 `square_mm`。`--samples` 至少为 10。`--timeout 120` 将实时采样限为 120 秒，默认不限时。
- 脚本使用 [OpenCV 单目标定](https://docs.opencv.org/4.x/d9/d0c/group__calib3d.html) 求解 `plumb_bob` 模型。`checkerboard.max_rms_px` 限制所有角点的整体重投影 RMS，默认 1 像素。只有精度与覆盖范围都通过检查才写文件。若多数视角都偏高，先检查光照、对焦、棋盘平整度、打印横纵比例和镜头模型。
- 默认写入所选配置对应的内参文件。已有文件时加 `--force` 才会备份并替换。`--output /路径/结果.yaml` 可另存，启动时需指定相同的 `calibration_file`。交付时单独归档机体目录，避免将一台相机的实测结果套用给另一台。

## 采集和发布参数

| 参数 | 行为 |
|---|---|
| `device_id`、`width`、`height` | 设备序号或路径。Linux 下序号、`/dev/video0` 和 `/dev/v4l/by-id/...` 直接走 V4L2。包内源码模板为 640×480，机体模板为 1920×1080 |
| `fourcc`、`capture_fps`、`buffer_size` | 默认请求 MJPG、30 fps、2 个设备缓冲。可用 `v4l2-ctl -d /dev/video0 --list-formats-ext` 查看支持的模式，该命令由 `v4l-utils` 提供 |
| `fps` | ROS 发布上限，包内源码模板 30 Hz，机体模板 20 Hz。设备实际出帧率受光照和曝光影响。读帧失败时尝试重连 |
| `exposure_ms` | 0 沿用相机原有曝光模式。正数请求 V4L2 手动曝光，精度为 0.1 毫秒。正常退出时尝试恢复原值和模式 |
| `image_topic`、`info_topic` | 默认 `/usb_cam/image_raw` 与 `/usb_cam/camera_info`。图像为 bgr8，时间戳取自读帧返回时刻。精确同步需另外验证采集延迟 |
| `publish_rectified`、`rect_topic` | 默认关闭。打开后保留原图，有订阅者时才计算 `/usb_cam/image_rect`，需要有效内参 |

原图、矫正图和相机信息共用光学帧与时间戳。[CameraInfo 定义](https://github.com/ros/common_msgs/blob/noetic-devel/sensor_msgs/msg/CameraInfo.msg)中 `K`、`D` 对应原图，`P` 左侧 3×3 对应矫正图。下游使用矫正图时请避免二次去畸变。

## 安装外参与 TF

`extrinsics.yaml` 中的 `mount_xyz_q: []` 默认不产生 TF。测得安装位姿后按 `[x, y, z, qx, qy, qz, qw]` 填写。前三项为光心在 `base_frame` 下的位置，单位米。后四项为 `camera_link` 在 `base_frame` 下的单位四元数，标量项最后。也可用启动参数 `mount_xyz_q:="x y z qx qy qz qw"` 临时指定实测值。

`publish_tf: true` 且安装位姿有效时，节点广播 `base_link → camera_link → camera_optical_frame`。三帧名称分别由 `base_frame`、`camera_link`、`frame_id` 指定。按 [ROS REP 103](https://github.com/ros-infrastructure/rep/blob/master/rep-0103.rst)，相机安装帧的轴为前、左、上，光学帧为右、下、前。两者共用光心。由 URDF 或其他节点维护 TF 时，设置 `publish_tf: false`。

移动棋盘只能得到相机与棋盘之间的相对位姿。求机体安装外参还需要机体坐标系中的已知参考。请单独测量安装位姿，勿将棋盘位姿或 `CameraInfo.R` 写入安装外参。
