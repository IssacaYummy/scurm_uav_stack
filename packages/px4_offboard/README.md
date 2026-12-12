# PX4 Offboard 自主飞行（C++ / ROS 2 Humble）

`px4_offboard/offboard_mission` 支持**全程在 Offboard 模式下完成起飞、航点飞行与降落**，无需先在 Position 模式手动起飞再切 Offboard。完整流程为：预发送设定点 → 切入 Offboard（或保持已在 Offboard）→ 在 Offboard 下确认预飞检查并解锁 → Offboard 离地过渡（兼容 PX4 `COM_SPOOLUP_TIME` + `MPC_TKO_RAMP_T` 推力爬升）→ 平滑爬升与悬停 → 航点飞行 → Offboard 控速垂直降落 → 确认着地后普通上锁（异常/超时自动回退至 PX4 `AUTO_LAND`）。先启动原有 OpenVINS 链路；本包不启动相机、VIO 或 DDS Agent。

默认起飞高度 **1 m**，按起飞机头方向飞行方形航线并返回起飞点，随后在 Offboard 模式下以 **0.45 m/s** 垂直降落并上锁。参数位于 `config/mission.yaml`。每个航点为相对起飞点的 `[前向, 右向]` 偏移，单位米，**不是相对前一航点的增量**。设置 `fly_route: false` 表示只起飞、悬停、降落；设置 `offboard_land: false` 则在正常降落时也直接切 PX4 `AUTO_LAND`。自定义航线若不以 `[0, 0]` 结束，会在最后一个航点降落。

内部使用 PX4 本地 NED 反馈，目标高度为 `起飞点 z - takeoff_height_m`，保持起飞航向。离地阶段先发送明确向上的位置+速度设定点触发 PX4 `want_takeoff` 完成起转与推力爬升，确认离地后再通过单调无超调的三次 Hermite 插值平滑爬升至目标高度。到达位置容差、速度低于阈值且完成停留后才进入下一段。

## 编译

远程香橙派：

```bash
source ~/px4_ws/env.sh
cd ~/px4_ws
colcon build --packages-select px4_offboard --symlink-install --parallel-workers 1
source install/local_setup.bash
```

本地笔记本（如需本地构建）：

```bash
source /opt/ros/humble/setup.bash
cd /home/yummy/UAV_NAV/px4_ws
colcon build --packages-select px4_offboard --symlink-install --parallel-workers 1
source install/local_setup.bash
```

## 执行任务（香橙派）

先启动 OpenVINS 链路，确认 EV 融合和位置/速度有效。每次只在一台电脑运行一个任务节点，避免两端同时发布控制指令。首次无桨检查通信和模式应答，飞行时保留遥控器切模式接管能力。**注意**：请通过下面的服务让节点发命令在 Offboard 下解锁，不要用遥控器解锁拨杆在 Offboard 模式下解锁（PX4 会拒绝非手动模式的遥控器解锁）。

```bash
source ~/px4_ws/env.sh
ros2 run px4_offboard offboard_mission --ros-args \
  --params-file ~/px4_ws/src/px4_offboard/config/mission.yaml
```

默认 `auto_start: false`，启动节点不会切模式或解锁。在另一个香橙派终端执行（飞机处于 Position/Stabilized/Offboard 等任意模式、未解锁且着地均可直接触发）：

```bash
source ~/px4_ws/env.sh
ros2 service call /offboard_mission/start std_srvs/srv/Trigger '{}'
```

启动服务检查状态、位置/速度、着地反馈、VIO 新鲜度/频率、未在校准、安全开关已解除且飞机未解锁。接受后以 20 Hz 预发送设定点 2 秒，切入 Offboard（若已在 Offboard 则直接通过），在 Offboard 模式下确认 PX4 `pre_flight_checks_pass` 通过后再发送普通解锁，并完成离地、爬升、航点、降落与上锁。命令以 1 Hz 重试，并有反馈超时；ACK 接受不替代状态确认。不使用强制解锁/上锁或绕过预飞检查。

任务中请求在当前位置降落：

```bash
ros2 service call /offboard_mission/land std_srvs/srv/Trigger '{}'
```

首次调用 `~/land` 在定位健康且 `offboard_land: true` 时执行 Offboard 控速降落；在 Offboard 降落期间再次调用 `~/land` 会立即切换至 PX4 `AUTO_LAND`。

显式添加 `-p auto_start:=true` 会等待条件满足后自动执行一次任务。结束后不自动循环；下一次任务无需切换回 Position 模式，直接再次调用 `~/start` 即可。

## 关键起降参数

- `liftoff_target_height_m`（默认 `0.4`）、`liftoff_speed_m_s`（默认 `0.3`）：离地过渡阶段的向上设定点，确保 PX4 触发 `want_takeoff` 并平稳度过 `COM_SPOOLUP_TIME` 与 `MPC_TKO_RAMP_T`，同时避免在地面等待推力爬升期间误触垂直跟踪误差保护。
- `liftoff_altitude_m`（默认 `0.08`）、`liftoff_timeout_s`（默认 `12.0`）：确认 `!landed && !ground_contact` 且相对起飞点上升达到该高度后切入平滑爬升；超时未离地则安全降落/上锁。
- `offboard_land`（默认 `true`）、`land_speed_m_s`（默认 `0.45`）：正常降落保持 Offboard 模式，锁定当前 XY、令 `position.z = NaN` 并发送向下速度前馈 `velocity.z = +land_speed_m_s`；该速度需大于 `1.1 * LNDMC_Z_VEL_MAX`（PX4 默认 `0.25` 时即 `>= 0.275 m/s`）以触发 PX4 着地检测。

## 异常与接管

- 默认状态话题 `/fmu/out/vehicle_status_v1` 对应当前 `VehicleStatus.MESSAGE_VERSION=1`，可通过 `status_topic` 调整；节点同时可选订阅 `/fmu/out/failsafe_flags` 用于预飞检查失败诊断日志。
- 定位/VIO 失效、EKF 坐标重置、越界、跟踪误差、任务超时或 Offboard 降落超时：已解锁时自动回退申请 PX4 `NAV_LAND`（允许 `AUTO_LAND` 及无定位时的 `DESCEND`），未解锁时停止任务。`require_vio: false` 用于不使用 VIO 的 SITL/GPS 测试。
- 确认 PX4 进入 `AUTO_LAND`/`DESCEND` 后停止 Offboard 心跳/设定点，让飞控管理下降；收到持续着地反馈后才发送普通上锁。不在空中主动上锁。
- 遥控器或 PX4 切出任务模式后，立即停止控制和心跳，不会抢回模式或重新解锁。
- 状态断流或降落模式申请超时后停止心跳；节点退出或电脑失联后的动作由 PX4 `COM_OF_LOSS_T`、`COM_OBL_RC_ACT` 等参数决定。`Ctrl+C` 仅结束节点，不等于已完成降落；正常停止飞行应使用降落服务或遥控器。

`target_system/target_component` 默认 `1/1`，`source_system/source_component` 默认 `1/191`。本包生成任务设定点，不替代 PX4 的碰撞规避、围栏和失联策略。

协议依据：[PX4 v1.16 ROS 2 Offboard 示例](https://docs.px4.io/v1.16/en/ros2/offboard_control)、[PX4 v1.16 Offboard 模式](https://docs.px4.io/v1.16/en/flight_modes/offboard)。
