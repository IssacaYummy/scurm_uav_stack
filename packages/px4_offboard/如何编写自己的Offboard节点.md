# 如何编写自己的 PX4 Offboard 控制节点

本文面向本工程的 **ROS 2 Humble + C++17 + px4_msgs + PX4 uXRCE-DDS**，以多旋翼的位置控制为主，带你完成接口确认、创建自己的节点、实现任务逻辑、配置编译、仿真验证和真机接入。

示例目标：接到启动请求后，预发送控制心跳与设定点，切入 Offboard，解锁，平滑上升 1 m，按自定义航点移动，最后交给 PX4 自动降落，确认着地后普通上锁。

本目录已经有完整实现 [src/offboard_mission.cpp](src/offboard_mission.cpp)、[config/mission.yaml](config/mission.yaml) 和 [README.md](README.md)。下面通过复制完整实现得到独立的 `my_offboard`，再逐层讲解怎样编写和修改。这样按步骤操作后得到的是可编译的完整节点，而不是缺少成员变量或回调的代码片段。教程只增加本文档；文中的创建文件、编译和运行命令供你按步骤执行。

## 1. 先明确 Offboard 节点负责什么

```text
相机 + IMU → OpenVINS → odom_to_px4 → PX4 EKF2
                                          │
                              vehicle_local_position
                                          ↓
用户启动请求 → 自己的 Offboard 节点 → 心跳 / 轨迹设定点 / 模式命令
                                          ↓
                           PX4 位置环 → 速度环 → 姿态环 → 电机
```

位置 Offboard 节点负责“下一时刻希望飞机到哪里、以多快的速度运动”；PX4 负责底层闭环。通常不需要自己发送电机 PWM，也不需要在节点里重新实现 PX4 的位置 PID。

OpenVINS 给出的是状态估计，Offboard 给出的是控制目标。控制节点应使用 **PX4 融合后的本地位置**作为反馈。`/fmu/in/vehicle_visual_odometry` 有消息，只能说明外部视觉输入链路在发布

### 1.1 三类输出缺一不可

| 输出 | 作用 | 本教程的发送方式 |
| --- | --- | --- |
| `OffboardControlMode` | 告诉 PX4 外部控制器在线，并指定控制层级 | 任务接管期间 20 Hz |
| `TrajectorySetpoint` | 指定本地位置、速度前馈和航向 | 与心跳一起 20 Hz 更新 |
| `VehicleCommand` | 请求模式切换、解锁、降落、上锁 | 需要时发送，等待反馈，至多按 1 Hz 重试 |

PX4 要求进入 Offboard 前收到超过 1 秒的在线信号，运行中频率保持高于 2 Hz。本工程选择 20 Hz、预发送 2 秒。ROS 2 中维持在线状态的是 `OffboardControlMode`，恒定位置设定点在协议上不要求与它同频；教程统一周期发送，方便更新轨迹。依据：[PX4 v1.16 Offboard 模式](https://docs.px4.io/v1.16/en/flight_modes/offboard)。

## 2. 确认开发环境和消息版本

### 2.1 设置工作空间

本地笔记本，在每个新终端中执行：

```bash
source /opt/ros/humble/setup.bash
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
export ROS_DOMAIN_ID=0
export ROS_LOCALHOST_ONLY=0
export PX4_WS=/home/yummy/UAV_NAV/px4_ws
source "$PX4_WS/install/local_setup.bash"
```

如果实际部署目录是香橙派的 `~/px4_ws`，把 `PX4_WS` 换成：

```bash
export PX4_WS="$HOME/px4_ws"
```

其余命令使用同一个 `PX4_WS`。先设置它，再加载该目录的 `install/local_setup.bash`。不要在不同机器之间照抄绝对路径。

当前仓库的 `px4_ws/env.sh` 指向 `~/UAV_NAV/px4_ws/install/local_setup.bash`，不能据此假设远程同名脚本也适合当前安装位置。上面的显式设置便于核对路径。

### 2.2 检查依赖

```bash
ros2 pkg prefix rclcpp
ros2 pkg prefix px4_msgs
ros2 pkg prefix std_srvs
colcon list --base-paths "$PX4_WS/src"
ros2 interface show px4_msgs/msg/OffboardControlMode
ros2 interface show px4_msgs/msg/TrajectorySetpoint
ros2 interface show px4_msgs/msg/VehicleStatus
```

工程已经有 `px4_msgs`、`px4_offboard` 和 Agent 源码，无需再创建第二份同名包。如果依赖还没构建，先在第 10 节使用 `--packages-up-to px4_offboard`。

新环境缺依赖时，在已安装 ROS 2 Humble、colcon、rosdep 的前提下执行：

```bash
cd "$PX4_WS"
rosdep install --from-paths src/px4_msgs src/px4_offboard --ignore-src -r -y
```

### 2.3 对齐飞控与 px4_msgs

`px4_msgs` 的字段布局必须与正在运行的 PX4 固件匹配。升级固件时同时核对消息定义和话题版本。本文以 PX4 v1.16 官方协议说明为参考，具体字段以工程源码和实际固件为准。

本地可检查：

```bash
rg -n 'MESSAGE_VERSION|pre_flight_checks_pass' \
  "$PX4_WS/src/px4_msgs/msg/VehicleStatus.msg"
```

当前源码 `VehicleStatus.MESSAGE_VERSION = 1`，现有节点默认订阅 `/fmu/out/vehicle_status_v1`。连接 Agent 后再检查实际接口：

```bash
ros2 topic list -t
ros2 topic info /fmu/out/vehicle_status_v1 --verbose
```

若实际固件只有 `/fmu/out/vehicle_status`，先核对消息版本，再配置 `status_topic`。仅改名字不能修复消息布局不匹配。其他话题也应以实际列表为准；多机命名空间下还需要相应调整话题。

## 3. 确认需要的 PX4 接口

### 3.1 节点发布的话题

| 话题 | ROS 2 类型 | 主要内容 |
| --- | --- | --- |
| `/fmu/in/offboard_control_mode` | `px4_msgs/msg/OffboardControlMode` | `position=true` 等控制层级标志 |
| `/fmu/in/trajectory_setpoint` | `px4_msgs/msg/TrajectorySetpoint` | NED 位置、速度、加速度、yaw |
| `/fmu/in/vehicle_command` | `px4_msgs/msg/VehicleCommand` | 命令号、参数、目标和来源 ID |

### 3.2 节点订阅的话题

| 话题 | ROS 2 类型 | 用途 |
| --- | --- | --- |
| `/fmu/out/vehicle_status_v1` | `px4_msgs/msg/VehicleStatus` | 模式、解锁状态、failsafe、预飞检查 |
| `/fmu/out/vehicle_local_position` | `px4_msgs/msg/VehicleLocalPosition` | PX4 本地位置/速度、有效标志、EKF reset 计数 |
| `/fmu/out/vehicle_land_detected` | `px4_msgs/msg/VehicleLandDetected` | 是否着地 |
| `/fmu/out/vehicle_command_ack` | `px4_msgs/msg/VehicleCommandAck` | 命令接受、拒绝或执行中等结果 |
| `/fmu/in/vehicle_visual_odometry` | `px4_msgs/msg/VehicleOdometry` | 本工程额外监测 VIO 输入是否新鲜 |

最后一个是旁听 ROS 2 侧的外部视觉发布者；它不是 PX4 对视觉融合结果的确认。

这些接口需要存在于实际固件的 `dds_topics.yaml`。本仓库对应文件为：

```text
firmware-work/PX4-Autopilot/src/modules/uxrce_dds_client/dds_topics.yaml
```

其中 `publications` 表示飞控向 ROS 2 发布，`subscriptions` 表示飞控接收。修改这个 YAML 后需要重新构建和部署固件才生效；本教程所用接口已列在当前本地文件中，先检查运行中的固件，不必为写节点而修改固件。

### 3.3 QoS 设置

PX4 输出通常是 Best Effort。ROS 2 默认 Reliable 订阅可能无法与之匹配，表现为能看到话题却没有回调。

```cpp
const auto feedback_qos = rclcpp::SensorDataQoS().keep_last(20);

position_sub_ = create_subscription<px4_msgs::msg::VehicleLocalPosition>(
  "/fmu/out/vehicle_local_position", feedback_qos,
  [this](px4_msgs::msg::VehicleLocalPosition::ConstSharedPtr msg) {
    position_ = *msg;
    position_received_ = seconds();  // steady_clock 接收时刻
  });

mode_pub_ = create_publisher<px4_msgs::msg::OffboardControlMode>(
  "/fmu/in/offboard_control_mode", 10);
```

`SensorDataQoS` 的 Best Effort / Volatile 适合接收这些反馈；上面默认 Reliable / Volatile 的发布者可匹配飞控的 Best Effort / Volatile 读端。最终用 `ros2 topic info ... --verbose` 检查两端配置。依据：[PX4 uXRCE-DDS QoS](https://docs.px4.io/v1.16/en/middleware/uxrce_dds#px4-ros-2-qos-settings)。

## 4. 先弄清坐标和单位

### 4.1 TrajectorySetpoint 使用 PX4 本地 NED 坐标

| 分量 | 正方向 | 单位 |
| --- | --- | --- |
| `position[0]` / x | 本地北向 | m |
| `position[1]` / y | 本地东向 | m |
| `position[2]` / z | 向下 | m |
| `velocity[0..2]` | 同一世界坐标轴 | m/s |
| `yaw` | 北向为 0，朝东为 +π/2 | rad |
| `yawspeed` | 绕向下 z 轴的角速度 | rad/s |

室内未建立可靠真北参考时，应理解为 **PX4 当前估计器的本地轴**，不要把 x 轴直接当成测量得到的地理北。控制目标和反馈必须属于同一个本地坐标系。

起飞时读到 `(x0, y0, z0)`，上升 `h` 米的目标是：

```cpp
goal = {x0, y0, z0 - h};
```

不要假设起飞点是 `(0, 0, 0)`，也不要用 `z=+1` 表示上升 1 m。

### 4.2 “向前飞”需要把机头方向转换到世界坐标

本工程 YAML 航点是相对起飞点、按起飞航向定义的 `[前向, 右向]`：

```cpp
x_goal = x0 + std::cos(yaw0) * forward - std::sin(yaw0) * right;
y_goal = y0 + std::sin(yaw0) * forward + std::cos(yaw0) * right;
z_goal = z0 - height;
```

每一对都是相对同一个起飞点的偏移，**不是相对上一航点的增量**。例如 `[0.5, 0.0, 0.5, 0.5]` 表示先到前方 0.5 m，再到前方 0.5 m、右方 0.5 m 的位置。

如果希望按实时机头方向发送速度，应使用当前 `heading` 做旋转；若按起飞方向飞，使用启动时保存的 `yaw0`。

### 4.3 不要直接把 VIO/ROS 坐标填进 PX4 设定点

标准 ROS ENU 到 NED 的向量转换是 `(N,E,D)=(y_ENU,x_ENU,-z_ENU)`，标准机体 FLU 到 FRD 是 `(前,右,下)=(x_FLU,-y_FLU,-z_FLU)`。但 OpenVINS 的初始化世界系不一定是地理 ENU。

本工程 `odom_to_px4.cpp` 对 OpenVINS 的世界 FLU 做转换并发布 `POSE_FRAME_FRD`；这不能被简单替换成“所有 odom 都是 ENU”。姿态、速度及协方差也要遵循各自坐标约定。编写位置任务时直接使用 `/fmu/out/vehicle_local_position` 和它的 `heading` 构造目标，避免另做一套未经验证的世界系对齐。

## 5. 创建自己的节点文件

### 5.1 当前工程：在已有包里添加独立可执行程序

执行前确认目标文件尚不存在，避免覆盖自己的实现：

```bash
cd "$PX4_WS/src/px4_offboard"
cp -n src/offboard_mission.cpp src/my_offboard.cpp
cp -n config/mission.yaml config/my_mission.yaml
```

编辑 `src/my_offboard.cpp`，将构造函数的节点名称：

```cpp
: Node("offboard_mission")
```

改为：

```cpp
: Node("my_offboard")
```

再把 `main()` 异常日志里的 `rclcpp::get_logger("offboard_mission")` 改成 `rclcpp::get_logger("my_offboard")`。C++ 类名 `OffboardMission` 可以保留；两个源文件分别编译成独立程序。若要改成 `MyOffboard`，同时改类声明、构造函数名和 `make_shared` 中的类型。

这里有三个不同的名字：

| 名称 | 示例 | 决定什么 |
| --- | --- | --- |
| ROS 2 包名 | `px4_offboard` | `ros2 run` 第一个参数 |
| 可执行程序名 | `my_offboard` | CMake target 和 `ros2 run` 第二个参数 |
| 运行时节点名 | `my_offboard` | YAML 节点键、`~/start` 等私有服务的路径 |

改完节点名后，`~/start` 自动变成 `/my_offboard/start`，`~/land` 自动变成 `/my_offboard/land`。

### 5.2 从空工作空间开始时怎样建包

这是另一个场景；**当前工程已有包，不执行下面的创建命令**。在新的空工作空间里可用：

```bash
mkdir -p ~/my_px4_ws/src
cd ~/my_px4_ws/src
ros2 pkg create --build-type ament_cmake --license Apache-2.0 \
  px4_offboard --dependencies rclcpp px4_msgs std_srvs
```

再放入与目标固件匹配的 `px4_msgs`、控制源文件、CMake 和 YAML。首次写节点可采用本目录的完整源码作为起点；下面逐项解释其实现。

## 6. 按功能理解并编写节点

本节代码是核心逻辑说明；第 5 节复制的源文件已经包含完整成员、回调和实现，不需要把以下片段再次叠加进去。

### 6.1 节点骨架和定时器

节点的基本结构是：

```cpp
class MyOffboard : public rclcpp::Node
{
public:
  MyOffboard() : Node("my_offboard")
  {
    // 1. 声明参数。
    // 2. 创建三个发布者及反馈订阅者。
    // 3. 创建 ~/start、~/land 服务。
    // 4. 定时更新状态机并发送消息。
    timer_ = create_wall_timer(
      std::chrono::milliseconds(50), [this]() { tick(); });
  }

private:
  void tick();
  rclcpp::TimerBase::SharedPtr timer_;
};
```

入口程序必须初始化 ROS、实例化节点、执行回调和关闭 ROS：

```cpp
int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<MyOffboard>());
  rclcpp::shutdown();
  return 0;
}
```

定时回调里不要 `sleep()`、等待服务完成或执行长时间规划。单线程执行器中，这会同时阻塞反馈接收和心跳发送。耗时规划可放在独立线程或独立节点，并明确共享数据的同步方式。

### 6.2 参数与时间

```cpp
height_ = declare_parameter<double>("takeoff_height_m", 1.0);
auto_start_ = declare_parameter<bool>("auto_start", false);
```

高度、速度和超时应检查为有限正数；航点数量应为偶数，坐标必须有限，且落在任务允许范围内。完整实现的 `positive()`、`id()` 和构造函数负责这些检查。

PX4 消息的 `timestamp` 用微秒：

```cpp
const auto stamp = static_cast<uint64_t>(
  get_clock()->now().nanoseconds() / 1000);
```

在 uXRCE-DDS 时间同步正常的标准链路中，ROS 侧按上述方式填时间；不要另减一个猜测的飞控启动时间。消息时间戳不要直接填纳秒。见 [PX4 uXRCE-DDS 时间戳说明](https://docs.px4.io/v1.16/en/middleware/uxrce_dds#changes-from-fast-rtps)。

反馈“多久没收到”、命令重试和任务持续时间使用 `std::chrono::steady_clock`，避免系统时间调整影响超时。不要直接拿未经确认处于同一时间基准的飞控时间与电脑时间相减。当前实现使用 wall timer 和 steady clock；SITL 首次保持实时运行，不添加 `use_sim_time:=true`。若以后采用 `/clock` 或仿真加速，需要统一调整计时设计。

### 6.3 发布位置模式心跳

```cpp
px4_msgs::msg::OffboardControlMode mode{};
mode.timestamp = stamp;
mode.position = true;
mode_pub_->publish(mode);
```

`{}` 使其他 bool 为 false。位置控制只需要打开 `position`。这些标志按控制层级有优先级，不是“全部设为 true 就功能齐全”。

### 6.4 发布轨迹设定点：明确有限值和 NaN

```cpp
const float nan = std::numeric_limits<float>::quiet_NaN();
px4_msgs::msg::TrajectorySetpoint sp{};
sp.timestamp = stamp;
sp.position = {target_x, target_y, target_z};
sp.velocity.fill(nan);      // 这里示范纯位置目标，无速度前馈
sp.acceleration.fill(nan);
sp.jerk.fill(nan);
sp.yaw = target_yaw;
sp.yawspeed = nan;
setpoint_pub_->publish(sp);
```

其中 `target_x/y/z/yaw` 为 `float`。`NaN` 表示该量不参与控制，`0` 表示明确指定为零，语义不同。消息默认初始化的数组是零，不会自动变成 NaN。

本工程实际 `publish_setpoint()` 同时填写 `position` 和 `velocity_`：位置是闭环目标，速度是前馈。悬停时速度前馈归零；航段中使用轨迹导数。加速度、jerk、yawspeed 未使用时设为 NaN。消息字段依据本地 [TrajectorySetpoint.msg](../px4_msgs/msg/TrajectorySetpoint.msg)。

### 6.5 发送模式、解锁和降落命令

命令的基础封装：

```cpp
void send_command(uint32_t code, float p1 = 0.0F, float p2 = 0.0F)
{
  px4_msgs::msg::VehicleCommand cmd{};
  cmd.timestamp = static_cast<uint64_t>(get_clock()->now().nanoseconds() / 1000);
  cmd.command = code;
  cmd.param1 = p1;
  cmd.param2 = p2;
  cmd.target_system = target_system_;
  cmd.target_component = target_component_;
  cmd.source_system = source_system_;
  cmd.source_component = source_component_;
  cmd.from_external = true;
  command_pub_->publish(cmd);
}
```

完整实现中的函数叫 `command()`，还包含重试节流、待确认命令记录以及降落参数设置。上面的基础封装用于说明字段，不能替代完整的降落处理。

| 动作 | 命令 | 关键参数 | 需要等待的状态 |
| --- | --- | --- | --- |
| 进入 Offboard | `VEHICLE_CMD_DO_SET_MODE` | `param1=1`, `param2=6` | `nav_state == NAVIGATION_STATE_OFFBOARD` |
| 普通解锁 | `VEHICLE_CMD_COMPONENT_ARM_DISARM` | `param1=1`, `param2=0` | `arming_state == ARMING_STATE_ARMED` |
| 降落 | `VEHICLE_CMD_NAV_LAND` | 不指定经纬度/航向等目标时，相应参数按完整实现填 NaN | `nav_state == NAVIGATION_STATE_AUTO_LAND` |
| 普通上锁 | `VEHICLE_CMD_COMPONENT_ARM_DISARM` | `param1=0`, `param2=0` | 未解锁状态 |

这里 `param2=6` 是 PX4 自定义主模式编号；**不是** `VehicleStatus` 的 Offboard 状态枚举。当前消息中 `NAVIGATION_STATE_OFFBOARD=14`，状态判断使用命名常量，不拿 6 比较 `nav_state`。

目标 ID 默认 `1/1`，来源默认 `1/191`；真实目标 ID 应与飞控匹配，多机系统必须区分。`VehicleCommandAck` 中的 target 指向命令发送方，所以要按自己的 `source_system/source_component` 和待处理 `command` 过滤 ACK。

ACK 的 ACCEPTED 不应代替实际状态检查：模式切换看 `nav_state`，解锁看 `arming_state`，降落看模式和着地反馈。TEMPORARILY_REJECTED 可以等待条件改善后限频重试；永久拒绝应报告原因并停止当前启动流程。参考：[PX4 ROS 2 Offboard 示例](https://docs.px4.io/v1.16/en/ros2/offboard_control)。

### 6.6 启动与降落服务

使用 `std_srvs/srv/Trigger` 创建：

```text
/my_offboard/start  → 检查条件、保存起点、进入预发送阶段
/my_offboard/land   → 请求终止当前任务并进入降落阶段
```

默认 `auto_start=false`。节点启动后只等待；只有显式启动请求被接受后才开始接管。服务返回 `success=true` 表示请求被接收，不等于已起飞或已降落。

启动前至少检查：

- 飞控状态、位置/速度和着地反馈均新鲜。
- `xy_valid/z_valid/v_xy_valid/v_z_valid` 为 true，坐标、速度及航向为有限数。
- `failsafe=false`，预飞检查通过，飞机未解锁且已着地。
- 室内 VIO 场景的外部视觉输入新鲜、频率满足配置要求；同时独立确认 EKF 正在融合。

启动成功时保存 `origin_`、起飞航向和 EKF reset 计数。当前实现接收重复/旧时间戳数据时不会刷新反馈新鲜度。

## 7. 用状态机组织完整控制流程

不要用“启动后第 100 帧解锁、第 200 帧起飞”代替反馈确认。通信延迟、预飞检查和估计器初始化时间会变化。

| 阶段 | 主要行为 | 进入下一阶段的条件 |
| --- | --- | --- |
| `Idle` | 等待启动服务 | 启动条件全部满足 |
| `Prestream` | 20 Hz 发送当前起点设定值和心跳 | 持续 2 秒且反馈正常 |
| `Mode` | 维持设定点，限频请求 Offboard | 实际模式反馈为 Offboard |
| `Arm` | 维持设定点，限频请求普通解锁 | 实际反馈为已解锁 |
| `Takeoff` | 平滑改变 z 到 `z0-height` | 到达目标、速度足够小并悬停指定时长 |
| `Flight` | 按航点生成连续目标 | 航点达到并停留，直到任务结束 |
| `Landing` | 请求 PX4 NAV_LAND；确认 AUTO_LAND 后交还轨迹控制 | 持续着地反馈后普通上锁，最终确认未解锁 |
| `Finished` / `Aborted` | 不再发送任务控制和切换命令 | 下一次显式启动重新检查条件 |

启动请求在已解锁时会被拒绝，避免误把空中当前位置当作新的地面起点。

### 7.1 平滑航段怎样写

从 `p0` 到 `p1`，总时长为 `T`，使用三次插值：

```text
u = clamp((t-t0)/T, 0, 1)
s = 3u² - 2u³
p(t) = p0 + (p1-p0)s
v(t) = (p1-p0)6u(1-u)/T
```

对应核心 C++：

```cpp
const double u = std::clamp(elapsed / leg_duration_, 0.0, 1.0);
for (size_t i = 0; i < 3; ++i) {
  setpoint_[i] = leg_start_[i] + (goal_[i] - leg_start_[i]) * u * u * (3.0 - 2.0 * u);
  velocity_[i] = (goal_[i] - leg_start_[i]) * 6.0 * u * (1.0 - u) / leg_duration_;
}
```

`s` 的最大导数为 1.5，因此完整实现取：

```text
T = max(1 秒, 1.5×水平距离/水平速度上限, 1.5×垂直距离/垂直速度上限)
```

这样配置的速度是设定轨迹的峰值上限。它不保证实际飞机速度绝对不超限，也不是 jerk 有界的轨迹；更高要求可再采用加速度/jerk 约束的轨迹生成器。

### 7.2 航点完成判定

必须同时满足：轨迹时间结束、到实际目标的位置误差小于容差、实际速度低于阈值，并连续停留足够时长。只判断插值时间结束，会在飞机尚未到位时直接进入下一段。

本实现的 `begin_leg()` 建立新航段，`tick()` 推进并检查反馈。编写自己的任务时，主要修改目标选择部分，保留模式确认和反馈处理。

### 7.3 接管与异常处理

当前实现已有以下路径，修改任务时应保持它们的语义：

- 飞机已解锁且定位失效、EKF 坐标重置、跟踪误差过大、越界或任务超时：尝试请求 NAV_LAND。
- 飞控状态断流：停止任务输出，交由 PX4 的失联策略处理。
- 飞控或遥控器切出了 Offboard：停止发送任务控制，不循环抢回模式或重复解锁。
- 申请降落期间，在 PX4 尚未确认 AUTO_LAND 时继续维持设定点；确认进入 AUTO_LAND 后停止 Offboard 心跳和轨迹发布。
- 只有新鲜着地反馈持续成立后才发送普通上锁。PX4 如果已自动上锁，则直接依据状态结束任务。

定位失效时请求降落不代表一定能完成正常定点下降，实际动作取决于 PX4 仍可用的估计和 failsafe。`Ctrl+C` 只结束进程；正常结束飞行使用降落服务或遥控器接管。

## 8. 修改成你自己的任务

### 8.1 只起飞、悬停、降落

编辑 `config/my_mission.yaml`：

```yaml
my_offboard:
  ros__parameters:
    auto_start: false
    fly_route: false
    takeoff_height_m: 1.0
    hover_time_s: 5.0
```

这段只是需要修改的关键项；下一节给出完整 YAML。`fly_route=false` 时，不执行水平航点。

### 8.2 自定义方形或折线

```yaml
fly_route: true
waypoints_forward_right_m: [0.5, 0.0, 0.5, 0.5, 0.0, 0.5, 0.0, 0.0]
```

这是以起飞点为原点、边长 0.5 m 的方形。最后的 `[0,0]` 表示回到起点；没有它就会在最后航点请求降落。设置航点时同步检查 `max_radius_m`、`max_height_m`、总任务时间和场地范围。

### 8.3 自己生成圆形等连续轨迹

在 `Flight` 中可将航点插值替换为参数曲线，例如 NED 水平面圆：

```text
x = cx + R cos(ωt)
y = cy + R sin(ωt)
z = z0 - height
vx = -Rω sin(ωt)
vy =  Rω cos(ωt)
vz = 0
```

先通过 `begin_leg()` 平滑到圆的起点，再连续进入曲线。检查初始位置和速度的连续性、`R|ω|` 的速度、`Rω²` 的加速度、整条轨迹相对起飞点的最大半径，并定义圈数/结束时间和降落条件。仅把公式塞进定时器会缺少进入轨迹、结束任务和异常退出逻辑。

### 8.4 扩展为速度控制

纯速度模式的接口配置是：

```cpp
px4_msgs::msg::OffboardControlMode mode{};
mode.timestamp = stamp;
mode.velocity = true;  // position 保持 false

px4_msgs::msg::TrajectorySetpoint sp{};
sp.timestamp = stamp;
sp.position.fill(nan);
sp.velocity = {vx_ned, vy_ned, vz_ned};
sp.acceleration.fill(nan);
sp.jerk.fill(nan);
sp.yaw = yaw_target;
sp.yawspeed = nan;
```

这里速度是 NED 世界系速度，不能直接把机体前向速度填进 `velocity[0]`。纯速度为零表示期望停止移动，没有位置环时仍可能缓慢漂移。

也可在速度模式下让 `position[0/1]=NaN`、`position[2]=z_hold`，同时给定水平速度，形成水平速度与垂直位置的组合；需要有效的高度估计，垂直速度有限值将作为相应前馈。

这类更改需要一起修改设定点生成、有效估计检查、启动/停止、航点完成或时长判定，以及限幅逻辑。**只改 `mode.velocity=true` 不能把当前的位置任务变成完整速度任务。** 姿态、角速度控制还会用到不同设定点消息，应另按对应接口设计。

### 8.5 以后接入规划器

把规划器的目标输入接到任务层，在一个控制节点中完成坐标转换、目标有效期检查和设定点输出。规划器与任务节点不要同时向同一个 `/fmu/in/trajectory_setpoint` 发布。保留心跳调度、反馈确认和接管逻辑。

## 9. 配置构建、参数和启动入口

### 9.1 CMakeLists.txt 添加一个可执行程序

保留原有 `offboard_mission` target。在 `ament_package()` **之前**增加：

```cmake
add_executable(my_offboard src/my_offboard.cpp)
target_compile_features(my_offboard PUBLIC cxx_std_17)
ament_target_dependencies(my_offboard rclcpp px4_msgs std_srvs)
if(CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
  target_compile_options(my_offboard PRIVATE -Wall -Wextra -Wpedantic)
endif()
install(TARGETS my_offboard DESTINATION lib/${PROJECT_NAME})
```

现有文件已包含 `find_package(ament_cmake/rclcpp/px4_msgs/std_srvs REQUIRED)` 和 `install(DIRECTORY config DESTINATION share/${PROJECT_NAME})`，不用重复添加。`package.xml` 也已声明这些依赖。若新增加消息包或服务包，需要同时在 CMake 和 `package.xml` 声明。

### 9.2 完整的 config/my_mission.yaml

将第 5 节复制出的 YAML 顶层键改成 `my_offboard`。以下配置默认只起飞悬停降落，便于首次验证：

```yaml
my_offboard:
  ros__parameters:
    auto_start: false
    fly_route: false
    status_topic: /fmu/out/vehicle_status_v1
    target_system: 1
    target_component: 1
    source_system: 1
    source_component: 191
    takeoff_height_m: 1.0
    horizontal_speed_m_s: 0.3
    vertical_speed_m_s: 0.2
    waypoints_forward_right_m: [0.5, 0.0, 0.5, 0.5, 0.0, 0.5, 0.0, 0.0]
    hover_time_s: 5.0
    waypoint_hold_s: 2.0
    position_tolerance_m: 0.15
    velocity_tolerance_m_s: 0.15
    max_radius_m: 2.0
    max_height_m: 1.5
    max_tracking_error_m: 0.75
    prestream_time_s: 2.0
    command_timeout_s: 10.0
    settle_timeout_s: 15.0
    mission_timeout_s: 120.0
    position_timeout_s: 0.5
    status_timeout_s: 3.0
    land_feedback_timeout_s: 3.0
    require_vio: true
    vio_timeout_s: 0.35
    min_vio_rate_hz: 15.0
```

`require_vio=true` 适用于本工程的室内 VIO 链路；正常 GPS/SITL 测试可设为 false，但位置/速度有效和预飞检查仍需通过。YAML 键必须与运行时节点名称匹配，否则可能仍使用默认参数。

当前实现的参数在构造时读取，未实现动态参数更新回调。编辑 YAML 后重启节点加载；不要假设飞行中 `ros2 param set` 会同步更新所有内部控制变量。

### 9.3 可选：增加 launch 文件

直接 `ros2 run` 已能完成验证；需要统一启动入口时，创建 `launch/my_offboard.launch.py`：

```python
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    default_config = PathJoinSubstitution([
        FindPackageShare('px4_offboard'), 'config', 'my_mission.yaml'
    ])
    return LaunchDescription([
        DeclareLaunchArgument('config', default_value=default_config),
        Node(
            package='px4_offboard',
            executable='my_offboard',
            name='my_offboard',
            output='screen',
            parameters=[LaunchConfiguration('config')],
        ),
    ])
```

在 CMake 的 `ament_package()` 前增加：

```cmake
install(DIRECTORY launch DESTINATION share/${PROJECT_NAME})
```

在 `package.xml` 的 `<export>` 前增加运行依赖：

```xml
<exec_depend>launch</exec_depend>
<exec_depend>launch_ros</exec_depend>
```

这个 launch 只启动控制节点；Agent、相机、VIO 和里程计桥接需要先准备好。

## 10. 编译并检查注册结果

依赖已经安装构建时：

```bash
cd "$PX4_WS"
colcon build --packages-select px4_offboard \
  --symlink-install --parallel-workers 1
source install/local_setup.bash
ros2 pkg executables px4_offboard
```

首次构建本工作空间依赖时使用：

```bash
cd "$PX4_WS"
colcon build --packages-up-to px4_offboard \
  --symlink-install --parallel-workers 1
source install/local_setup.bash
```

预期可执行程序列表包含 `offboard_mission` 和 `my_offboard`。若找不到后者，先检查 CMake target、install 规则、编译结果以及当前 source 的工作空间。

修改 `.cpp` 或 CMake 后重新编译。参数文件通过 `--params-file` 使用源码目录路径时，重启节点即可读取修改后的内容；使用 launch 安装路径时，也应检查安装目录中的实际文件。

## 11. 先在 SITL 完成闭环验证

以下步骤需要电脑已经具备 PX4 SITL 和 Gazebo 所需依赖。SITL 仿真验证的是控制流程；真机的标定、外部视觉和串口链路仍需单独验证。

### 11.1 启动仿真与 Agent

终端 A，在本地 PX4 源码目录启动模拟器：

```bash
cd /home/yummy/UAV_NAV/firmware-work/PX4-Autopilot
make px4_sitl gz_x500
```

终端 B，加载第 2 节的 ROS 环境后启动 UDP Agent：

```bash
MicroXRCEAgent udp4 -p 8888
```

PX4 v1.16 客户端使用 XRCE-DDS 2.x，应使用兼容的 Agent 2.x；当前工作空间有 Agent 2.4.2 构建产物。串口真机 Agent 与 UDP SITL Agent是不同接入方式，此处使用 UDP。见 [PX4 uXRCE-DDS 安装与版本说明](https://docs.px4.io/v1.16/en/middleware/uxrce_dds#micro-xrce-dds-agent-installation)。

启动 QGroundControl 查看预飞检查和模式。确认 `/fmu/out/...` 数据出现，并核对 `status_topic`。同时接入多架飞行器时，先使用独立 ROS domain 或命名空间，避免本例默认绝对话题混入真机。

### 11.2 启动自己的节点

终端 C，使用已加载的环境和工作空间路径：

```bash
ros2 run px4_offboard my_offboard --ros-args \
  --params-file "$PX4_WS/src/px4_offboard/config/my_mission.yaml" \
  -p require_vio:=false
```

若配置了 launch，也可使用下面的入口，二选一即可。用于 SITL 的参数文件中要将 `require_vio` 设为 false：

```bash
ros2 launch px4_offboard my_offboard.launch.py \
  config:="$PX4_WS/src/px4_offboard/config/my_mission.yaml"
```

终端 D 检查节点、参数和服务：

```bash
ros2 node info /my_offboard
ros2 param get /my_offboard auto_start
ros2 param get /my_offboard require_vio
ros2 service list -t
```

尚未启动任务时，应保持未解锁状态。`Idle` 中没有持续发送任务心跳，因此这时不能用“没有心跳”判断节点坏了。

### 11.3 明确触发仿真任务

确认连接的是 SITL 后执行：

```bash
ros2 service call /my_offboard/start std_srvs/srv/Trigger '{}'
```

预期按顺序看到：预发送 → Offboard 模式确认 → 解锁确认 → 上升 → 悬停 → AUTO_LAND → 着地 → 未解锁。若服务返回失败，按 `message` 处理缺失条件后再请求，不能通过忽略检查来继续。

需要提前结束当前任务时：

```bash
ros2 service call /my_offboard/land std_srvs/srv/Trigger '{}'
```

### 11.4 检查消息和频率

```bash
ros2 topic echo /fmu/out/vehicle_status_v1 --once --qos-reliability best_effort
ros2 topic echo /fmu/out/vehicle_local_position --once --qos-reliability best_effort
ros2 topic echo /fmu/out/vehicle_land_detected --once --qos-reliability best_effort
ros2 topic echo /fmu/out/vehicle_command_ack --qos-reliability best_effort
ros2 topic echo /fmu/in/trajectory_setpoint --once
ros2 topic hz /fmu/in/offboard_control_mode
ros2 topic hz /fmu/in/trajectory_setpoint
```

ACK 监听最好在启动服务之前打开。心跳和设定点在任务接管期间应接近 20 Hz，确认 AUTO_LAND 后停止是预期行为。ROS 侧观测到的发布频率不能单独证明飞控已接收，结合状态反馈和 PX4 控制台检查。

PX4 控制台中可执行：

```text
uxrce_dds_client status
listener offboard_control_mode -n 3
listener trajectory_setpoint -n 3
listener vehicle_local_position -n 3
listener vehicle_status -n 3
```

### 11.5 在仿真中验证异常分支

先验证正常起降，再验证：主动降落、遥控/地面站切换模式、控制进程退出、Agent 中断。检查切出后节点不抢回模式，失联后 PX4 按已配置策略动作。失联实验只在 SITL 中先做，记录实际生效的参数值与结果。

## 12. 接入香橙派和 OpenVINS 真机链路

### 12.1 先准备定位与通信

先启动已配置的 Agent、IMU 桥接、相机、OpenVINS、`odom_to_px4`，再启动 Offboard 节点。现有 `openvins.sh` 用于组合启动这些组件；使用前核对部署路径和脚本名称。本地目前是 `run_agnet.sh`，而 `openvins.sh` 调用远端 `~/px4_ws/run_agent.sh`，实际机器上需要对应文件存在。

手动启动 Agent 的命令形式为：

```bash
MicroXRCEAgent serial --dev /dev/ttyS7 -b 1500000 -v 4
```

这是当前工程已有的串口和波特率组合，实际按接线、设备权限及飞控配置核对。不要在已有组合启动脚本运行时再开第二个 Agent 争用串口。串口无权限时检查用户设备组与权限配置。

### 12.2 证明 PX4 已经有可用的本地估计

```bash
ros2 topic echo /fmu/out/vehicle_local_position --once --qos-reliability best_effort
ros2 topic echo /fmu/out/estimator_status_flags --once --qos-reliability best_effort
ros2 topic echo /fmu/in/vehicle_visual_odometry --once --qos-reliability best_effort
```

检查 `xy_valid/z_valid/v_xy_valid/v_z_valid`、坐标与航向的连续性，以及当前消息版本中实际存在的外部视觉融合标志。通过 QGroundControl 检查 EKF innovation、预飞失败原因和估计器状态。VIO 配置涉及 `EKF2_EV_CTRL`、高度参考、视觉噪声和时间延迟，按当前固件参数定义及已验证配置设置，不能用一组未经本机验证的参数替代这一步。

保持 `require_vio=true`。它只是对视觉输入的新鲜度检查，仍需上述 PX4 融合确认。

### 12.3 核对飞控失联与接管配置

在 QGroundControl 的参数和安全设置中核对：

- `COM_OF_LOSS_T`：Offboard 信号丢失判定超时。
- `COM_OBL_RC_ACT`：失去外部控制后的动作。
- 遥控器模式开关、RC/地面站丢失策略、电池保护、围栏和自动降落/上锁策略。

参数取值以实际固件显示为准。不要为了通过启动而关闭预飞检查、关闭关键保护或使用强制解锁。保留可用的人工接管方式。

### 12.4 分阶段验证

1. **拆桨地面检查**：检查设备链路、反馈和预飞条件、节点等待行为及服务路径。只有条件通过时才检查模式/解锁应答；拆桨状态无法验证起飞到达，任务可能进入跟踪超时/降落分支，不能据此判断完整飞行性能。
2. **首次悬停**：使用 `fly_route=false`，在适合飞行的场地验证起飞、悬停、降落和人工接管。
3. **短距离航点**：确认悬停与定位稳定后启用小范围航线，逐步调整速度和停留时间。

香橙派启动节点的形式与本地相同，只将 `PX4_WS` 设为真实部署目录。首次启动保持 `auto_start=false`。每次只在一台电脑运行一个控制节点，避免笔记本与香橙派同时向飞控发送设定点。

## 13. 录制数据并评价自己的节点

在启动任务前，用单独终端录制：

```bash
mkdir -p "$PX4_WS/bags"
ros2 bag record -o "$PX4_WS/bags/my_offboard_$(date +%Y%m%d_%H%M%S)" \
  /fmu/in/offboard_control_mode \
  /fmu/in/trajectory_setpoint \
  /fmu/in/vehicle_command \
  /fmu/in/vehicle_visual_odometry \
  /fmu/out/vehicle_command_ack \
  /fmu/out/vehicle_status_v1 \
  /fmu/out/vehicle_local_position \
  /fmu/out/vehicle_land_detected
```

话题名称按实际固件调整。结合 PX4 ULog 检查目标/实际轨迹、速度、模式转换、解锁状态、估计器 reset 和 failsafe。重点确认：

- 设定点是否连续，z 的方向是否正确。
- 实际跟踪误差和速度是否在任务范围内。
- 航点是否在实际到位并停留后切换。
- 降落时是否明确交还 PX4，结束时是否确认未解锁。

`ros2 bag play` 会重新发布录制的话题。含 `/fmu/in/*` 的控制日志只能在与真机隔离的 ROS domain/网络中回放；连接真机时做离线解析或只回放不含控制指令的数据。

## 14. 常见问题排查

| 现象 | 优先检查 |
| --- | --- |
| 能列出话题却收不到反馈 | QoS、话题版本、命名空间、消息定义、Agent 是否重连 |
| `vehicle_status missing/stale` | 是否实际为 `_v1`；当前 source 的 px4_msgs 是否与固件匹配 |
| `local position/velocity ... invalid` | PX4 EKF 的有效标志和融合条件；不是只看 OpenVINS 输出 |
| `visual odometry missing/stale` | odom_to_px4 是否发布、采样时间是否递增、频率是否足够 |
| SITL 启动被 VIO 检查拒绝 | 确认使用仿真定位后设 `require_vio=false` |
| Offboard 切换被拒绝 | 是否已预发送超过 1 秒、心跳是否稳定、控制层级所需估计是否有效 |
| 解锁被拒绝 | ACK、QGroundControl 预飞提示、飞控事件；不强制解锁 |
| 发了命令却没有状态变化 | target ID、ACK、模式枚举是否误用、链路消息是否真的到飞控 |
| 起飞方向反了 | NED z 向下，上升目标为 `z0-height` |
| “向前”实际上向侧面飞 | 是否把机体系目标当世界系，是否使用起飞航向旋转 |
| 改 YAML 没效果 | 顶层节点名、参数文件路径、运行中的节点、是否重启加载 |
| `No executable found` | CMake target/install、编译结果、source 路径 |
| 任务中频繁退出 | 状态/定位断流、EKF reset、跟踪误差、任务时限和真实日志 |
| Ctrl+C 后飞机仍在飞 | 进程结束不等于降落；查看 PX4 失联策略与实际模式 |
| AUTO_LAND 后没有 Offboard 心跳 | 当前实现有意交还 PX4，属正常行为 |

## 15. 源码阅读顺序与完成标准

建议按以下顺序阅读并修改 `src/my_offboard.cpp`：

1. 构造函数：参数、发布/订阅、服务和定时器。
2. `health()` / `start()`：启动条件和本地起点。
3. `publish_setpoint()` / `command()`：控制消息与模式命令。
4. `begin_leg()`：轨迹持续时间与航段初始化。
5. `tick()`：状态确认、轨迹更新、航点切换和异常路径。
6. `request_land()` / `abort()`：交还控制与任务停止。

完成自己的节点应能说明并验证：目标使用什么坐标；每个控制量何时为有限值或 NaN；切模式和解锁如何由反馈确认；轨迹怎样平滑进入和结束；输入失效、人工接管和进程退出后由谁控制；编译与部署使用哪一份源码、消息和参数。

## 16. 参考资料

- [本工程完整任务源码](src/offboard_mission.cpp)：本教程可编译起点，包含全部成员和回调。
- [本工程现有任务说明](README.md) 与 [完整参数](config/mission.yaml)。
- [本工程 px4_msgs 定义](../px4_msgs/msg/)：具体字段、消息版本和枚举以这里及实际固件为准。
- [PX4 v1.16 ROS 2 Offboard 示例](https://docs.px4.io/v1.16/en/ros2/offboard_control)：发布接口与模式命令。
- [PX4 v1.16 Offboard 模式](https://docs.px4.io/v1.16/en/flight_modes/offboard)：在线要求、控制层级与设定点组合。
- [PX4 v1.16 uXRCE-DDS](https://docs.px4.io/v1.16/en/middleware/uxrce_dds)：Agent、QoS、时间同步与 DDS 话题配置。
- [PX4 v1.16 ROS 2 用户指南](https://docs.px4.io/v1.16/en/ros2/user_guide)：环境、坐标约定与消息兼容性。
