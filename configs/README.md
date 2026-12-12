# 多机差异化配置中心（`configs/`）

所有无人机运行**同一份代码**，通过机载端环境变量 `DRONE_ID` 切换单机专属标定与参数目录（默认 `drone_testbed`）。

## 目录结构约定

每新增一台飞机（如 `drone_proto_a`、`drone_proto_b`、`drone_01`..`drone_04`），直接复制 `drone_testbed/` 并更新该机专属标定文件：

```text
configs/
└── <DRONE_ID>/
    ├── drone.env                    # ROS_DOMAIN_ID、串口设备、RMW 等单机环境变量
    ├── imu_bridge.yaml              # sensor_combined_to_imu 与 odom_to_px4 参数
    ├── mission.yaml                 # px4_offboard 航点任务参数
    ├── realworld_ego.yaml           # px4_ego_bridge 实机外参与安全边界
    └── openvins/
        ├── estimator_config.yaml    # OpenVINS 估计器配置
        ├── kalibr_imu_chain.yaml    # IMU 噪声模型
        └── kalibr_imucam_chain.yaml # 该机专属双目内参与 T_cam_imu 外参
```

## 切换方式

在目标无人机的 `~/.bashrc` 中设置（或运行 `scripts/setup_drone.sh <ssh_host> <DRONE_ID>` 自动写入）：

```bash
export DRONE_ID="drone_01"
```
