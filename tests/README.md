# 模板回归

在已加载 ROS Noetic 的干净 Ubuntu 20.04 工作空间执行 `bash tests/check_template.sh`。命令检查 catkin 构建、Google Test、安装资源、模拟外设和 ROS 接口，任一失败均返回非零。ROS 试验在独立网络及 PID 命名空间运行，需要 util-linux、iproute2、roscore 和 ROS 依赖。日志保存于 `logs/regression.*`。

配好独立的 PX4 SITL 和 Gazebo Classic 后，可在专用仿真环境运行 `bash tests/check_template.sh --sitl` 追加无头仿真。有桌面时用 `bash tests/check_template.sh --sitl-gui` 覆盖窗口退出，测试期间保持窗口打开。两种模式都会连续运行 C++、Python 两版任务，每轮结束检查进程和 11321、11355 端口。图形模式还要求 `/gazebo_gui` 在任务中响应。请勿在连接实际飞控的环境运行 SITL。外部 PX4 与设备驱动不属于基础单元测试环境。

| 场景 | 判定 |
|---|---|
| freshness | 过期定位不能就绪，旧速度被丢弃，水平合速限幅，速度流停止后回到 HOVER，FCU 状态失效后撤销权限 |
| authority | POSCTL 不允许降落，RPC 在途接管后不会继续切 AUTO.LAND |
| touchdown_ok、touchdown_reject | 高处误报落地、近地静止但未确认落地均不得锁桨。普通锁桨仅发一次，等待 armed=false，拒绝时不重试 |
| touchdown_loss、touchdown_takeover | 篡改落点不能为原下降续期，断流暂停。飞手接管后不再下降或锁桨 |
| touchdown_native、touchdown_early_lock | 飞控先行锁桨时也要有落地证据，空中锁桨不得判作任务成功 |
| sim_session | 预热中定位断流不能自动启动，正常降落后保持终态，无二次解锁 |
| hover_cpp、hover_py | 在偏移位置切入时按 map 控制。主动悬停取消任务、不同节点不可替当前目标请求降落。恢复不续飞，任务被杀后心跳失效 |
| reject_cpp、reject_py | 模拟已到点但降落请求被拒，两个任务均非零退出 |
| watch_cpp、watch_py | 使用实机脚本对接模拟服务，停发里程计，任务退出后控制器仍完成 4 轮请求，拒绝后可让权 |
| no_odom | 显式跳过外部里程计检查时，预检和运行配置一致 |
| stale_cpp、stale_py | 预置旧航点，分别加载缺项、空列表和拼写错误配置，脚本和 launch 不得发出任何目标 |
| platform_idle | 合成 IMU、点云和模拟飞控接入真实 FAST-LIO、桥接与控制器。上锁待机时按一次 Ctrl+C 退出，全程无航点与降落请求 |
| platform | 模拟桥接退出，检查飞控解锁、只有上锁缓存消息、飞控断连时保留控制器和通信，恢复连接且上锁后按 Ctrl+C 退出 |
| bridge_reject、bridge_exit | 使用真实桥接节点，注入异常协方差或终止桥接。仅保留新鲜源数据和模拟 MAVROS 位姿时，预检失败、运行中失去就绪，恢复数据不重启旧任务 |
| bridge_variance、bridge_unpaired | 高方差和不匹配的转发时戳不能通过预检。恢复后可就绪，运行中再次失效时执行定位超时流程 |
| slow_cpp、slow_py、slow_worker | 模拟响应缓慢，验证客户端总超时、控制主循环继续运行以及过期请求不会触发模式回退 |

`tests/test_peripherals.py` 使用合成图像、临时标定和模拟回执。固件须另外使用 Arduino Servo 和 Noetic rosserial 生成的 ros_lib 分别编译。上述检查不验证真实传感器外参、机械动作或现场飞行表现。

加载工作空间后运行 `python3 tests/test_camera_calibration.py`。测试从合成棋盘照片求解相机内参，检查停稳计时、逐帧重投影误差、剔除异常视角后补拍、YAML 读回、去畸变、重复视角、失败时保护已有文件和外参校验。无需连接相机。实机采集、A4 打印比例与安装位姿仍需按[相机说明](../src/uav_cam/README.md)核对。

`python3 tests/test_profiles.py` 校验 MID360、MID360S、MID360L 的档案隔离、SDK 型号键和 launch 参数传递，并检查示例拒绝不匹配的目标环境。不同网络命名空间仍共享本工作空间的文件锁，运行完整回归时请关闭同一工作空间的其他仿真。

`python3 tests/test_supervisor.py` 在临时目录中用替身进程检查启动互斥、机体平台按 Ctrl+C 的退出顺序与锁释放、状态未知时保护、同名控制器隔离、驱动与建图退出后保留通信、通信退出时清理。故障测试的模拟服务会故意拒绝请求，预期终态可为 `LAND_FAILED`，只验证软件状态机，未验证实际飞行结果。

另行运行 `bash tests/run_offline.sh` 验证六个定位相关包。测试复制临时工作空间，检查驱动 SDK 模拟、标定求解、150/200 Hz 合成 IMU、世界系与机体系点云、里程计转发及无控制输出。完整构建需要 Livox SDK2 以及[定位依赖](../docs/localization.md)。

验证三款模拟收包时，导出 `LIVOX_SDK2_ROOT` 指向 1.5.2 安装目录，检查日志包含 `PASS MID360l mock point cloud and IMU`。使用旧 SDK 时改为验证拒绝启动 MID360L。建图和标定还分别测试了整帧 `line=0` 的点云。离线测试不验证实际网络、固件和机体标定精度。
