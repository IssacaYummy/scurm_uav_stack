# PX4 IMU & VIO 桥接功能包（C++ / ROS 2 Humble）

```text
px4_ws/                       
├── src/
│   ├── px4_msgs/              消息包
│   ├── Micro-XRCE-DDS-Agent/  DDS Agent
│   └── px4_imu_bridge/        IMU 标定转换与 OpenVINS->PX4 视觉里程计桥接包
│       ├── package.xml
│       ├── CMakeLists.txt
│       ├── src/sensor_combined_to_imu.cpp
│       ├── src/odom_to_px4.cpp
│       ├── include/px4_imu_bridge/conversion.hpp
│       ├── include/px4_imu_bridge/odom_conversion.hpp
│       ├── config/imu_bridge.yaml
│       └── test/test_conversion.cpp
├── tools/
│   └── uart_rx_stats.cpp      独立串口底层寄存器诊断工具
├── build/
├── install/
└── log/
```

数据链：
1. **IMU 桥接（PX4 → OpenVINS / VINS-Fusion）**：`/fmu/out/sensor_combined`（＋ `/fmu/out/timesync_status` 同步监控）→ `sensor_combined_to_imu` → `/imu`（`sensor_msgs/msg/Imu`）。
2. **VIO 桥接（OpenVINS / VINS-Fusion → PX4 EKF2）**：`/ov_msckf/odomimu` 或 `/vins_estimator/imu_propagate`（`nav_msgs/msg/Odometry`）→ `odom_to_px4` → `/fmu/in/vehicle_visual_odometry`（`px4_msgs/msg/VehicleOdometry`）。

## 编译与启动（OrangePi）

```bash
source ~/px4_ws/env.sh
cd ~/px4_ws
colcon build --packages-select px4_imu_bridge --symlink-install --parallel-workers 1
source install/local_setup.bash

# 启动 IMU 转换节点
ros2 run px4_imu_bridge sensor_combined_to_imu

# 启动 OpenVINS -> PX4 视觉里程计桥接节点
ros2 run px4_imu_bridge odom_to_px4

# 启动 VINS-Fusion -> PX4 视觉里程计桥接节点
ros2 run px4_imu_bridge odom_to_px4 --ros-args -p vins_fusion_input:=true
```

加载参数文件启动：

```bash
ros2 run px4_imu_bridge sensor_combined_to_imu --ros-args \
  --params-file ~/px4_ws/src/px4_imu_bridge/config/imu_bridge.yaml

ros2 run px4_imu_bridge odom_to_px4 --ros-args \
  --params-file ~/px4_ws/src/px4_imu_bridge/config/imu_bridge.yaml
```

### `odom_to_px4` 参数说明

| 参数 | 默认值 | 含义 |
|---|---|---|
| `vins_fusion_input` | `false` | `false`：OpenVINS 模式（机体系速度 `VELOCITY_FRAME_BODY_FRD` + 协方差提取）；`true`：VINS-Fusion 模式（世界系速度转换 `G_FLU -> W_FRD`、`VELOCITY_FRAME_FRD`，未填充角速度与方差置 `NaN`） |
| `input_topic` | `/ov_msckf/odomimu`（VINS 模式下为 `/vins_estimator/imu_propagate`） | 视觉里程计输入话题（VINS 模式下自动兼容 `/vins_estimator/imu_propagate` 与 `/vins/imu_propagate`） |
| `output_topic` | `/fmu/in/vehicle_visual_odometry` | PX4 外部视觉里程计输入话题 |
| `imu_is_flu` | `false` | VIO 使用的 IMU 机体系是否为 FLU（默认 `false` 即 FRD） |
| `max_publish_rate_hz` | `30.0` | 向 PX4 发布的最大频率（Hz），避免串口带宽过载 |
| `max_position_jump_m` | `1.0` | 触发 `reset_counter` 自增的单步位置跳变阈值（米） |
| `diagnostics_period_sec` | `5.0` | 周期性位姿与频率状态日志间隔（秒） |

| 参数 | 默认值 | 含义 |
|---|---|---|
| `input_topic` | `/fmu/out/sensor_combined` | PX4 IMU 输入话题 |
| `timesync_topic` | `/fmu/out/timesync_status` | PX4 DDS 时间同步状态话题 |
| `output_topic` | `/imu` | 标准 IMU 输出话题 |
| `use_flu_frame` | `false` | `false` 保持 PX4 原生 FRD（前-右-下）；`true` 自动旋转为 FLU（前-左-上） |
| `frame_id` | `px4_imu_frd` | 坐标系名称（开启 `use_flu_frame` 时默认设为 `px4_imu_flu`） |
| `require_timesync_gate` | `false` | 设为 `true` 时在 DDS Timesync 达到稳态前不对外发布 `/imu` |
| `max_accel_gyro_skew_us` | `5000` | 允许加速度计与陀螺仪的最大采样相对偏移（微秒），范围内执行一阶线性插值对齐 |
| `max_dt_jitter_us` | `500` | 相邻帧间隔偏离硬件积分周期 `gyro_integral_dt` 整数倍的告警阈值（微秒） |
| `diagnostics_period_sec` | `5.0` | 周期性统计日志输出间隔（秒） |

## 核心特性与标定数据质量保障

1. **硬件采样时间戳保留与 Unix 纪元校验**：
   直接将 `timestamp`（微秒）无损拆分为秒和纳秒，绝不使用回调接收时刻 `now()` 替代；自动拦截未完成同步的飞控开机时间（Boot time）。
2. **基于 `gyro_integral_dt` 的丢帧计数与 Timesync 畸变检测**：
   对比相邻样本时间差 $\Delta t$ 与硬件积分周期 `gyro_integral_dt`，精确统计丢失的样本数（`dropped_samples`）及由 DDS 时间同步跳变导致的非整数倍周期抖动（`timesync_jitter`）。
3. **Timesync 稳态监控（`/fmu/out/timesync_status`）**：
   实时监测 RTT 与 `estimated_offset` 跳变，收敛后打印 `[READY] Timesync stable`，录制中途若发生滤波器重置（`estimated_offset == 0`）或大幅跳变会立即计数告警。
4. **加速度计异步相位一阶线性插值**：
   拒绝无效哨兵值 `RELATIVE_TIMESTAMP_INVALID`；对容差范围内的非零 `accelerometer_timestamp_relative`，在连续采样下利用前后帧线性插值对齐到陀螺仪采样时刻。
5. **可选 `FRD -> FLU` 转换与启动静态重力模长自检**：
   支持一键切换 `FRD` / `FLU` 右手坐标系；启动前 200 帧自动计算平均重力加速度模长并校验是否在 $9.81 \pm 0.5\,\text{m/s}^2$ 范围内。
6. **退出时打印 Kalibr 标定可用性成绩单（PASS / FAIL）**：
   按 `Ctrl+C` 停止节点时，自动汇总实测有效频率（供 Kalibr `imu.yaml` 的 `update_rate` 填写）、最大时间间隔、丢帧数、削顶（Clipping）与时间倒退次数，并给出 `[PASS]` 或 `[FAIL]` 结论。

## 测试

```bash
source ~/px4_ws/env.sh
cd ~/px4_ws
colcon test --packages-select px4_imu_bridge --event-handlers console_direct+
colcon test-result --test-result-base build/px4_imu_bridge --verbose
```
