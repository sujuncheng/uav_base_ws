# uav_client

提供阻塞式多航点任务。一次调用包含等待 HOVER、发送和续约目标、核实回执、最终请求降落和确认 LANDED。任务被拒绝、取消、接管、超时或失联时返回失败。已受理目标超时时，若仍持有权限，客户端也会请求降落。返回失败时须检查实际状态。

C++ 包声明 `<depend>uav_client</depend>`，在 Catkin 中加入 `uav_client` 组件，使用 `${catkin_INCLUDE_DIRS}` 和 `${catkin_LIBRARIES}`。接口见 [waypoints.hpp](include/uav_client/waypoints.hpp)，调用示例见 [C++ 任务](../uav_demo/src/waypoint_demo.cpp)。客户端使用默认回调队列并在等待期间执行 spinOnce，同一进程不要再用并发 spinner 处理该队列。

两版的 `landing_timeout` 采用单调时钟，从发现服务前起算，包含服务发现、调用响应和等待 LANDED。发现和响应各最多等待 2 秒，均不能突破总截止时间。ROS 1 已发出的服务调用无法撤回，超时只表示客户端不再等待。此时应核实实际状态，不自动重试。

Python 入口为 `from uav_client import run_waypoints_and_land`，参数见 [Python 任务](../uav_demo/scripts/waypoint_demo.py)。调用前初始化 ROS，运行期的 ROS 服务异常由任务入口处理。仅校验参数可用 `validate_mission`。

双方都使用米和度，默认固定 `map`。每轮只允许一个目标发布者。客户端适合整条航线，不能当作中间单点调用。需要到点后持续识别或切换控制模式时，应按 [控制协议](../uav_ctrl/README.md) 管理所有权、持续心跳、当前稳定状态和超时。
