#!/usr/bin/env bash

# 一键启动 / 停止 OpenVINS 链路（自动按 DRONE_ID 加载单机配置）
# ./openvins.sh       启动；已有会话时进入
# ./openvins.sh stop  停止
#
# tmux: Ctrl-b + 数字切换窗口；Ctrl-b d 后台退出

set -euo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
SESSION="openvins"
ENV_CMD="source \"$SCRIPT_DIR/env.sh\""

# 先停下游，再停上游
WINDOWS=(status odom openvins camera imu agent)

if [[ "${1:-}" == "stop" ]]; then
  if ! tmux has-session -t "$SESSION" 2>/dev/null; then
    echo "没有运行中的 $SESSION 会话"
    exit 0
  fi

  for w in "${WINDOWS[@]}"; do
    tmux send-keys -t "$SESSION:$w" C-c 2>/dev/null || true
    sleep 0.5
  done

  sleep 2
  tmux kill-session -t "$SESSION"
  echo "已停止 $SESSION 会话"
  exit 0
fi

if tmux has-session -t "$SESSION" 2>/dev/null; then
  echo "会话已存在，直接进入。重启请先运行：$0 stop"
  exec tmux attach-session -t "$SESSION"
fi

LAST_WINDOW=$(
  tmux new-session -d -P -F '#{window_id}' \
    -s "$SESSION" -n agent
)

tmux set-option -t "$SESSION" mouse on
tmux set-window-option -t "$LAST_WINDOW" automatic-rename off
tmux set-window-option -t "$LAST_WINDOW" allow-rename off

send_command() {
  local window_id="$1"
  local command="$2"

  tmux send-keys -t "$window_id" -l "cd \"\$HOME\" && $command"
  tmux send-keys -t "$window_id" Enter
}

run_next() {
  local name="$1"
  local wait_seconds="$2"
  local command="$3"
  local window_id

  window_id=$(
    tmux new-window -a -P -F '#{window_id}' \
      -t "$LAST_WINDOW" -n "$name"
  )

  tmux set-window-option -t "$window_id" automatic-rename off
  tmux set-window-option -t "$window_id" allow-rename off

  LAST_WINDOW="$window_id"
  send_command "$window_id" "$command"

  echo "启动 $name，等待 ${wait_seconds}s ..."
  sleep "$wait_seconds"
}

send_command "$LAST_WINDOW" \
  "$ENV_CMD && \"$SCRIPT_DIR/run_agent.sh\""
echo "启动 agent，等待 2s ..."
sleep 2

run_next imu 2 \
  "$ENV_CMD && ros2 run px4_imu_bridge sensor_combined_to_imu --ros-args --params-file \"\$UAV_CONFIG_DIR/imu_bridge.yaml\""

run_next camera 6 \
  "$ENV_CMD && ros2 launch realsense2_camera rs_launch.py camera_namespace:=camera camera_name:=camera enable_color:=false enable_depth:=true enable_infra1:=true enable_infra2:=true depth_module.infra_profile:=848x480x30 depth_module.depth_profile:=848x480x30 depth_module.infra1_format:=Y8 depth_module.infra2_format:=Y8 enable_sync:=true"

run_next openvins 4 \
  "$ENV_CMD && ros2 param set /camera/camera depth_module.emitter_enabled 0 && ros2 launch ov_msckf subscribe.launch.py config_path:=\"\$UAV_CONFIG_DIR/openvins/estimator_config.yaml\""

run_next odom 1 \
  "$ENV_CMD && ros2 run px4_imu_bridge odom_to_px4 --ros-args --params-file \"\$UAV_CONFIG_DIR/imu_bridge.yaml\""

run_next status 0 \
  "$ENV_CMD && python3 \"$SCRIPT_DIR/openvins_status.py\""

tmux select-window -t "$LAST_WINDOW"
exec tmux attach-session -t "$SESSION"
