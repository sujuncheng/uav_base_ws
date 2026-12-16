# uav_demo · 双语言航点模板

示例通过 [uav_client](../uav_client/README.md) 调用 [uav_ctrl 的业务接口](../uav_ctrl/README.md)。C++ 和 Python 共用 [waypoints.yaml](config/waypoints.yaml)。默认按定位启动时的固定 map 坐标执行 5 个航点，XYZ 单位米，可选第 4 项为偏航角（度）。省略偏航时锁定首次切入的航向。

单独运行时需要已有就绪控制器。两个版本只选一个，使用同一个节点名。

```bash
source devel/setup.bash
roslaunch uav_demo waypoint_cpp.launch
# 或
roslaunch uav_demo waypoint_py.launch
```

根目录脚本与两份 launch 共用 [任务配置入口](scripts/run_mission.py)。文件只接受 `waypoints`、`frame_id`、`startup_timeout`、`waypoint_timeout` 和 `landing_timeout`。字段拼写错误、重复键、缺少有效航点、无效超时均在发布前拒绝。launch 会先清空节点私有参数。直接用 rosrun 执行底层程序会绕过文件加载，不能靠增量写参数来切换任务。

推荐通过 `bash start_demo.sh --sim --cpp` 或 `bash start_demo.sh --physical --py` 连接已启动的示例平台，最后一个参数可传配置文件路径。直接用 roslaunch 时需自行核实 ROS 图和控制器模式，roslaunch 的退出码也不能代替任务结果。

1. 等待控制器、状态和回执连接。默认启动超时 90 秒。
2. 用非零时间戳发送目标并以 10 Hz 续约。同一 ID 仅在 HOVER 且未收到受理确认的初始阶段最多重发两次，不重置单点 45 秒期限。
3. 按 ID 验收到点。拒绝、取消、接管和状态丢失时退出，不自动继续。主动 hover 使当前任务终止。resume 仅恢复接收指令，须显式启动新任务。
4. 完成或已受理的航点超时时，在仍拥有控制权的情况下请求降落。仅全部航点成功且 60 秒内确认 LANDED 才返回 0。根目录脚本直接取得任务节点退出码。降落失败或等待超时后需检查控制器和飞控实际状态。

新赛事请在**独立工作空间**创建新包，可参考这里的任务协议和超时处理。视觉观测、阶段切换、外设确认策略和恢复点由赛事任务负责。不要在模板内累加各赛事流程。
