#!/usr/bin/env bash
# 统一机载 / 开发机 ROS 2 环境加载脚本
# 自动识别工作根目录（笔记本 ~/UAV_NAV 或香橙派 ~），并按 DRONE_ID 绑定单机配置目录。
# 用法: source <path>/scripts/env.sh

if [ -n "${UAV_ROOT:-}" ]; then
  _uav_root="$UAV_ROOT"
elif [ -d "$HOME/UAV_NAV/uav_deps_ws" ]; then
  _uav_root="$HOME/UAV_NAV"
else
  _uav_root="$HOME"
fi

export UAV_ROOT="$_uav_root"
export UAV_DEPS_WS="$UAV_ROOT/uav_deps_ws"
export UAV_APP_WS="$UAV_ROOT/uav_app_ws"
export UAV_STACK_DIR="$UAV_APP_WS/src/scurm_uav_stack"
export DRONE_ID="${DRONE_ID:-drone_testbed}"
export UAV_CONFIG_DIR="$UAV_STACK_DIR/configs/$DRONE_ID"

if [ -f "$UAV_CONFIG_DIR/drone.env" ]; then
  # shellcheck disable=SC1090
  source "$UAV_CONFIG_DIR/drone.env"
fi

export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp}"
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"
export ROS_LOCALHOST_ONLY="${ROS_LOCALHOST_ONLY:-0}"
export PX4_SERIAL_DEV="${PX4_SERIAL_DEV:-/dev/ttyS7}"
export PX4_SERIAL_BAUD="${PX4_SERIAL_BAUD:-1500000}"

# shellcheck disable=SC1091
source /opt/ros/humble/setup.bash
if [ -f "$UAV_DEPS_WS/install/setup.bash" ]; then
  # shellcheck disable=SC1090
  source "$UAV_DEPS_WS/install/setup.bash"
fi
if [ -f "$UAV_APP_WS/install/local_setup.bash" ]; then
  # shellcheck disable=SC1090
  source "$UAV_APP_WS/install/local_setup.bash"
fi

unset _uav_root
