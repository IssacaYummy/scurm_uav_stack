# SCURM 2027 UAV Onboard Software Stack (`scurm_uav_stack`)

RMUC 2027 微型自主无人机集群机载端**全部自研 ROS 2 功能包、多机差异化配置与部署脚本**统一仓库。

配合底座工作空间 `uav_deps_ws`（Underlay）构成标准的双层 ROS 2 工作空间架构：

```text
uav_deps_ws/                          # [底座 Underlay] 编译慢、极少改、全机队共用
└── src/
    ├── px4_msgs/                     # 上游 release/1.16（v1.16.2）
    ├── Micro-XRCE-DDS-Agent/         # 上游 v2.4.2
    ├── open_vins/                    # Fork: my-openvins
    └── ego-planner-swarm/            # Fork: my-ego

uav_app_ws/                           # [自研 Overlay] 编译仅数秒、高频迭代
└── src/
    └── scurm_uav_stack/              # 本仓库
        ├── packages/
        │   ├── px4_imu_bridge/       # PX4 IMU 转换与 OpenVINS -> EKF2 里程计桥接
        │   ├── px4_offboard/         # Offboard 起降、悬停与航点状态机
        │   └── px4_ego_bridge/       # PX4 <-> EGO-Planner 坐标桥接与轨迹跟踪器
        ├── configs/                  # 按 DRONE_ID 隔离的多机专属标定与运行参数
        ├── scripts/                  # env.sh / openvins.sh / ego.sh / sync_build.sh / setup_drone.sh
        └── repos/onboard.repos       # 一键拉取 uav_deps_ws 的 vcstool 清单
```

---

## 1. 新机载板（Orange Pi）从零部署

### 1.1 拉取自研主仓与底座依赖

```bash
mkdir -p ~/uav_deps_ws/src ~/uav_app_ws/src
git clone <你的 scurm_uav_stack 仓库URL> ~/uav_app_ws/src/scurm_uav_stack

# 使用 vcstool 拉齐全部 4 个底座仓库
sudo apt install -y python3-vcstool
vcs import ~/uav_deps_ws/src < ~/uav_app_ws/src/scurm_uav_stack/repos/onboard.repos
```

### 1.2 编译底座工作空间 `uav_deps_ws`（首次执行，平时无需重编）

> Orange Pi 内存受限，务必保留 `MAKEFLAGS=-j2` 与 `--parallel-workers 1`；OpenVINS 依赖 Ceres Solver 2.1.0。

```bash
source /opt/ros/humble/setup.bash
cd ~/uav_deps_ws
MAKEFLAGS=-j2 colcon build \
  --packages-up-to px4_msgs microxrcedds_agent ov_msckf ego_planner \
  --symlink-install --parallel-workers 1 \
  --cmake-args \
    -DCMAKE_BUILD_TYPE=Release \
    -DCeres_DIR=$HOME/.local/ceres-2.1.0/lib/cmake/Ceres \
    -DUAGENT_SUPERBUILD=OFF \
    -DUAGENT_P2P_PROFILE=OFF \
    -DUAGENT_USE_SYSTEM_FASTDDS=ON \
    -DUAGENT_USE_SYSTEM_FASTCDR=ON \
    -DUAGENT_USE_SYSTEM_LOGGER=ON
```

### 1.3 编译自研应用层 `uav_app_ws`（几秒完成）

```bash
source /opt/ros/humble/setup.bash
source ~/uav_deps_ws/install/setup.bash
cd ~/uav_app_ws
MAKEFLAGS=-j2 colcon build --symlink-install --parallel-workers 1 --cmake-args -DCMAKE_BUILD_TYPE=Release
```

### 1.4 绑定机身 ID 与快捷环境

在开发笔记本执行（将 `opi` 与 `drone_testbed` 替换为目标机别名与机身 ID）：

```bash
./scripts/setup_drone.sh opi drone_testbed
```

---

## 2. 日常多机同步与发版

- **开发期热同步（笔记本 → 机载板）**：
  ```bash
  ./scripts/sync_build.sh --host opi
  ./scripts/sync_build.sh --host opi --no-build   # 仅同步 YAML/脚本
  ```
- **外场实飞定版（多台飞机完全对齐）**：
  1. 笔记本提交、打 Tag 并推送到 GitHub（例如 `flight-20261215`）；
  2. 各台无人机执行 `cd ~/uav_app_ws/src/scurm_uav_stack && git pull --rebase` 并编译 `uav_app_ws`。

---

## 3. 单元测试

```bash
source ~/UAV_NAV/uav_app_ws/src/scurm_uav_stack/scripts/env.sh
cd ~/UAV_NAV/uav_app_ws
colcon test --packages-select px4_imu_bridge --event-handlers console_direct+
colcon test-result --test-result-base build/px4_imu_bridge --verbose
```
