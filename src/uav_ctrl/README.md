# uav_ctrl · 独立飞行执行节点

在 ROS 主线程处理状态转移及目标，每个周期发送设定点（默认 20 Hz）。后台 [MavrosWorker](src/mavros_worker.hpp) 串行执行切模式、解锁、普通锁桨和降落 RPC。切换会话、接管或授权过期会撤销排队请求，服务回退前再次检查授权。已经发出的 RPC 无法撤回。可选 PX4 速度参数写入默认关闭，仅在预热前、未解锁且非 OFFBOARD 时执行。

## 启动与默认值

```bash
source devel/setup.bash
roslaunch uav_ctrl ctrl.launch if_physical:=true
```

默认实机模式，无自动解锁。显式 launch 参数优先于 [配置文件](config/uav_ctrl.yaml)。只传入 `config_file` 时保留其中的模式和里程计话题。自动启动例外，需显式 `sim_auto_start:=true` 且同时满足 `if_physical:=false` 和仿真时钟。仿真推荐用根目录脚本。每个控制器实例服务一轮飞行，接管、失联或上锁后须检查实际状态并重新启动实例。

## 底座输入

| 话题 | 用途和条件 |
|---|---|
| `/mavros/state` | 连接、解锁与模式。默认 2.5 秒超时 |
| `/mavros/extended_state` | OFFBOARD 末段读取飞控着陆检测结果。入场要求 IN_AIR，落地要求新鲜的 ON_GROUND。其余控制模式不依赖该话题 |
| `/mavros/local_position/pose` | `map` 融合位姿，默认 0.5 秒超时 |
| `/mavros/local_position/velocity_local` | 用三维速度模长判断是否稳定，缺失时不确认到点 |
| `/Odometry` | 实机默认启用。要求 `camera_init → body`，对应 `ext_odom_topic` |
| `/mavros/odometry/out` | 与原始里程计同时启用，检查 `odom → base_link`、位姿、协方差及原始时间戳，对应 `bridge_odom_topic`。仅说明桥接已发布，不能证明 EKF2 已采纳 |

各输入需使用同一时钟域，时间戳非零、递增且在有效期内。未来容差默认 0.1 秒，同时按单调时钟检查接收超时。无效消息不刷新有效期。实机不可启用 `/use_sim_time`。参见 [时间检查](src/freshness.hpp)。

预检要求有效期内至少两对同采样时戳的源数据与桥接输出。运行时缓存最多 64 个未配对时戳，两个回调可按任意顺序到达。仅匹配且位置方差合格的帧更新外部定位有效期。`max_position_variance` 取值范围为 (0, 0.1] m²，默认 0.1 m²，与桥接告警值一致。高方差时撤销 ready，持续没有合格配对超过 `ext_odom_timeout` 时沿用原定位超时流程。该检查不表示 EKF2 已融合。独立定位入口仅提供 `/localization/quality`，无需启动本节点。

## 业务接口

下表统一省略前缀 `/uav_ctrl/`。话题按控制器视角描述。

| 名称 | 类型 | 行为 |
|---|---|---|
| `localization_status` | 发布 std_msgs/String | `POSE_STALE` 位姿无效或过期，`SOURCE_STALE` 缺原始数据，`BRIDGE_STALE` 缺有效转发，`POSE_ONLY` 未启用里程计检查，`OK` 三路数据有效。另有 `BRIDGE_UNPAIRED` 表示两路各自更新但未匹配到同一帧，`HIGH_VARIANCE` 表示最近配对质量不合格 |
| `bridge_delay` | 发布 std_msgs/Float64，匹配到同一采样时戳时报告转发回调相对原始回调的到达时间差，单位秒。回调顺序颠倒时为负，不能用它推断飞控融合延迟 |
| `cmd_pose` | 订阅 geometry_msgs/PoseStamped | 时间戳兼作目标 ID。默认 1 秒有效，必须晚于上一条已接收指令。重复当前 ID 不重置进度 |
| `goal_heartbeat` | 订阅 std_msgs/Time | 同一发布节点以 10 Hz 发送当前目标的原始 stamp。默认 1 秒无心跳会取消并保持当前位置，设为 0 可关闭该监测 |
| `cmd_pose_ref` | 订阅 geometry_msgs/PoseStamped | 连续 `map` 位置参考，独立状态 `POSE_REF`。要求从 HOVER 接入，自动检查来源、时戳、围栏和领先距离。停止刷新后在当前位置悬停 |
| `cmd_touchdown` | 订阅 geometry_msgs/PoseStamped | 仅供当前连续位置参考的发布者接续发送。固定 `map` XY，Z 填机体落稳时的预期高度，全零四元数。保持 OFFBOARD 直到落地锁桨 |
| `cmd_vel` | 订阅 geometry_msgs/TwistStamped | 新鲜的线速度和 angular.z。XY 按向量限幅，默认 0.8 m/s。指令默认 0.5 秒失效，失效后保持当前位置 |
| `hover` | std_srvs/Trigger | 取消执行并锁定 PAUSED。拒绝后续位置和速度指令 |
| `resume` | std_srvs/Trigger | 满足权限与定位条件时回到 HOVER，等待新目标。不会恢复旧目标 |
| `land` | std_srvs/Trigger | 原有飞控自动降落入口。TOUCHDOWN 期间拒绝该服务。目标执行期间仅接受当前命令发布节点的请求。success 仅表示调度结果，需等待终态 |
| `state`、`ready` | 发布 std_msgs/String、std_msgs/Bool | 内部状态和控制条件。ready 为真仍须遵守当前目标所有权 |
| `accepted_stamp`、`rejected_stamp` | 发布 std_msgs/Time | 目标已受理或已拒绝 |
| `cancelled_stamp`、`reached_stamp` | 发布 std_msgs/Time | 未完成目标被取消，或本次目标已达到过稳定条件。回执会重复发送，按 ID 匹配和去重 |
| `arrived` | 发布 std_msgs/Bool | 当前持续稳定状态。位置、偏航或速度超限会撤销，不能将旧的到点事件当成当前稳定状态 |

默认 `map` 及空帧均使用定位启动时的固定前左上坐标。显式 `takeoff` 才读取 relative_xy、relative_z、relative_yaw。`cmd_pose` 的全零四元数表示采用初次切入时的航向。输入定位四元数必须有效。机体速度用 `base_link`，兼容 `body` 仅表示同一 FLU 命令约定，不查询 TF。世界速度用 `map`。本节点不做传感器外参校准。

同一时间只允许一个指令源。当前航点到达后可由原节点发送下一航点。不同源或位置与速度之间交接请先 hover、停止旧发布者、resume，再发送新指令。节点名用于防止协作时误抢权，不提供网络身份认证。

### 连续位置参考

使用 `cmd_pose_ref` 时，由任务持续发送位置参考，典型频率 20 Hz。控制器在 HOVER 接受首条合格指令，进入 `POSE_REF` 后只接受同一发布节点。指令必须使用 `map`、有效的递增时间戳、有限且位于围栏内的 XYZ，距实测位置不得超过 `max_carrot_dist`。控制器另外按巡航速度和最大偏航速度限制参考点的推进，输出 XYZ 位置与零速度前馈。

该接口仅接受纯航向单位四元数或全零四元数。**在 `cmd_pose_ref` 和 `cmd_touchdown` 上，全零表示不指定偏航角、发送零偏航角速度。** 此约定和普通航点不同。连续位置参考不用航点回执与心跳，业务节点根据 `state`、`ready`、实测位姿和速度判断状态。参考超时取 0.30 秒和 `pose_timeout` 的较小值。断流时控制器锁定当前位置，仍在飞行的任务应结束本次引导，不能自行恢复旧轨迹。普通位置航点、连续位置参考、速度指令三种接口互斥。正常交接需先暂停，确认 PAUSED，再恢复至 HOVER。

### OFFBOARD 末段缓降和普通锁桨

任务先在 `POSE_REF` 完成对准、释放航向并稳定高度。原发布节点改为以 20 Hz 或更高频率发布 `cmd_touchdown`，沿用完全相同的水平目标。每帧更新时间戳，保持目标不变。Z 使用起飞定位原点下的**机体落稳高度**，同高平台填 0，低 25 cm 的平台填 −0.25 m。入场相对该高度须在 (0.02, 0.70] m，水平误差至多 0.15 m，三维速度至多 0.20 m/s，飞控报告在空中。位置、速度、姿态、定位、围栏和控制权均须有效。

进入 `TOUCHDOWN` 后 `ready=false`，仍需连续发送 `cmd_touchdown`。控制器仅向 MAVROS 发布一个 `PositionTarget` 流，保持水平位置、零偏航角速度，忽略绝对偏航与位置 Z，沿竖向给出缓降速度。正常流程不调用飞控降落服务。

- `touchdown_speed_mps` 默认 0.14，允许 0.05 至 0.30。下降速度指令以 0.6 m/s² 为最大变化率。
- `touchdown_contact_mps` 默认 0.30，范围为缓降速度至 0.40。进入末段至少 0.6 秒、接近预期落稳高度、竖向速度绝对值连续 0.30 秒不超过 0.04 m/s 时，使用该下降指令。两项均受 `max_vel_cmd_z` 限制。部分 PX4 固件在落地检测中检查主动下降指令，详见 [PX4 落地检测](https://docs.px4.io/v1.16/en/advanced_config/land_detector) 和 [v1.16.2 源码](https://github.com/PX4/PX4-Autopilot/blob/v1.16.2/src/modules/land_detector/MulticopterLandDetector.cpp#L202-L215)。控制器不修改飞控参数。
- 正常锁桨要求至少两条不同时间戳的 `ON_GROUND`，首末间隔至少 0.10 秒。另核对倾角不超过 15°、高度误差至多 0.12 m、水平误差至多 0.15 m、合速度至多 0.10 m/s 及竖向停稳。仅位置接近地面或悬停不会触发锁桨。通过后仅请求一次 `/mavros/cmd/arming(false)`，无强制上锁、无重复请求。以飞控实际 `armed=false` 和落地证据确认成功。飞控自行锁桨时也需满足落地复核。
- 控制流或落地状态失效、倾角超过 15°、水平误差大于 0.18 m、超出高度范围或末段超过 18 秒（单调时钟另限 25 秒）时，在仍持权且定位有效的情况下转 `PAUSED`，停止缓降并保持位置。飞手接管立即让权。底座原有的定位超时、越界应急降落策略仍生效，可能触发 AUTO.LAND。

## 故障和终态

| 情况 | 行为 |
|---|---|
| WAIT_FCU → PRE_OFFBOARD → WAIT_OFFBOARD | 连续检查定位、围栏和状态，失效则重新等待。只有已解锁且处于 OFFBOARD 才进入 HOVER |
| HOVER / POSE_CTRL / POSE_REF / VEL_CTRL / PAUSED | 退出 OFFBOARD 优先让权。定位超时或已经越界且仍持有控制权时进入 LANDING。位姿无效时不继续生成位置目标 |
| TOUCHDOWN | OFFBOARD 末段。正常锁桨请求发出后继续发送设定点，等待飞控确认，飞手接管时让权 |
| LANDING | 尝试降落服务，被拒时才尝试 AUTO.LAND。未确认时最多再请求三轮。进入 AUTO.LAND 后停止发送设定点和重复服务 |
| LAND_FAILED | 请求仍未确认，需飞手处理。保留监控，有有效位姿且仍在 OFFBOARD 时保持位置。不会自行继续航线 |
| RELEASED / LINK_LOST | 飞手或飞控接管、状态失效。撤销授权，停止输出，不自动重新切换或解锁 |
| LANDED / DISARMED | 观察到 AUTO.LAND 后上锁，或 TOUCHDOWN 期间有有效落地证据并上锁，进入 LANDED。其他上锁为 DISARMED。依赖飞控落地检测，未接独立触地开关 |

定位不可用时无法保证保持位置或自动降落。现场须验证飞控本机 [Offboard 丢失行为](https://docs.px4.io/main/en/flight_modes/offboard) 与人工接管。位置模式的速度是参考点推进和前馈参数，实际速度由飞控闭环决定。
