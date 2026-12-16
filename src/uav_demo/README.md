# uav_demo · 双语言航点模板

示例通过 [uav_client](../uav_client/README.md) 调用 [uav_ctrl 的业务接口](../uav_ctrl/README.md)。C++ 和 Python 共用 [waypoints.yaml](config/waypoints.yaml)。默认按定位启动时的固定 map 坐标执行 5 个航点，XYZ 单位米，可选第 4 项为偏航角（度）。省略偏航时锁定首次切入的航向。

单独运行时需要已有就绪控制器。两个版本只选一个，使用同一个节点名。

```bash
source devel/setup.bash
roslaunch uav_demo waypoint_cpp.launch
# 或
roslaunch uav_demo waypoint_py.launch
```

两份 launch 均先清空任务私有参数再加载配置。根目录脚本在文件校验通过后一次替换 `/waypoint_demo`，不影响其他节点。不要手动向旧命名空间增量加载航点。

1. 等待控制器、状态和回执连接。默认启动超时 90 秒。
2. 用非零时间戳发送目标并以 10 Hz 续约。同一 ID 仅在 HOVER 且未收到受理确认的初始阶段最多重发两次，不重置单点 45 秒期限。
3. 按 ID 验收到点。拒绝、取消、接管和状态丢失时退出，不自动继续。主动 hover 使当前任务终止。resume 仅恢复接收指令，须显式启动新任务。
4. 完成或已受理的航点超时时，在仍拥有控制权的情况下请求降落。仅全部航点成功且 60 秒内确认 LANDED 才返回 0。根目录脚本直接取得任务节点退出码。降落失败或等待超时后需检查控制器和飞控实际状态。

新赛事请在**独立工作空间**创建新包，可参考这里的任务协议和超时处理。视觉观测、阶段切换、外设确认策略和恢复点由赛事任务负责。不要在模板内累加各赛事流程。
