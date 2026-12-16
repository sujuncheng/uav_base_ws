# 模板回归

在已加载 ROS Noetic 的干净 Ubuntu 20.04 工作空间执行 `bash tests/check_template.sh`。命令检查 catkin 构建、Google Test、安装资源、模拟外设和 ROS 接口，任一失败均返回非零。ROS 试验在独立网络及 PID 命名空间运行，需要 util-linux、iproute2、roscore 和 ROS 依赖。日志保存于 `logs/regression.*`。

配好独立的 PX4 SITL 和 Gazebo Classic 后，可在专用仿真环境运行 `bash tests/check_template.sh --sitl` 追加无头仿真。有桌面时用 `bash tests/check_template.sh --sitl-gui` 覆盖窗口退出，测试期间保持窗口打开。两种模式都会连续运行 C++、Python 两版任务，每轮结束检查进程和 11321、11355 端口。图形模式还要求 `/gazebo_gui` 在任务中响应。请勿在连接实际飞控的环境运行 SITL。外部 PX4 与设备驱动不属于基础单元测试环境。

| 场景 | 判定 |
|---|---|
| freshness | 过期定位不能就绪，旧速度被丢弃，水平合速限幅，速度流停止后回到 HOVER，FCU 状态失效后撤销权限 |
| authority | POSCTL 不允许降落，RPC 在途接管后不会继续切 AUTO.LAND |
| sim_session | 预热中定位断流不能自动启动，正常降落后保持终态，无二次解锁 |
| hover_cpp、hover_py | 在偏移位置切入时按 map 控制。主动悬停取消任务、不同节点不可替当前目标请求降落。恢复不续飞，任务被杀后心跳失效 |
| reject_cpp、reject_py | 模拟已到点但降落请求被拒，两个任务均非零退出 |
| watch_cpp、watch_py | 使用实机脚本对接模拟服务，停发里程计，任务退出后控制器仍完成 4 轮请求，拒绝后可让权 |
| no_odom | 显式跳过外部里程计检查时，预检和运行配置一致 |

`tests/test_peripherals.py` 使用合成图像、临时标定和模拟回执。固件须另外使用 Arduino Servo 和 Noetic rosserial 生成的 ros_lib 分别编译。上述检查不验证真实传感器外参、机械动作或现场飞行表现。
