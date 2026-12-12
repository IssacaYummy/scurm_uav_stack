#!/usr/bin/env bash

# 机载 EGO-Planner 实飞控制与录包一键脚本（自动按 DRONE_ID 加载配置）
# ./ego.sh              启动规划+飞控跟踪(tmux 会话 ego)
# ./ego.sh dry          仅启动建图与规划(enable_controller:=false)
# ./ego.sh start        调用 ~/start 起飞并进入规划跟踪
# ./ego.sh land         调用 ~/land 降落
# ./ego.sh goal X Y [Z] 发送 world 系目标点 (默认 Z=1.0)
# ./ego.sh rec [标签]   录制实飞回放数据包 (-s mcap)
# ./ego.sh rec stop     结束当前录包并保存 metadata.yaml
# ./ego.sh stop         停止录包与 EGO-Planner tmux 会话

set -euo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
SESSION="ego"
ENV_CMD="source \"$SCRIPT_DIR/env.sh\""

TOPICS=(
  /drone_0_grid/grid_map/occupancy_inflate
  /drone_0_grid/grid_map/occupancy
  /drone_0_plan_vis/optimal_list
  /drone_0_plan_vis/goal_point
  /drone_0_plan_vis/global_list
  /drone_0_plan_vis/init_list
  /drone_0_plan_vis/a_star_list
  /goal_pose
  /position_cmd
  /drone_0_planning/bspline
  /tf
  /tf_static
  /planner/odom
  /planner/camera_pose
  /fmu/out/vehicle_local_position
  /fmu/out/vehicle_status_v1
  /fmu/out/vehicle_land_detected
  /fmu/out/failsafe_flags
  /fmu/in/offboard_control_mode
  /fmu/in/trajectory_setpoint
  /fmu/in/vehicle_command
  /fmu/in/vehicle_visual_odometry
)

load_env() {
  set +u
  # shellcheck disable=SC1091
  source "$SCRIPT_DIR/env.sh"
  set -u
}

print_help() {
  cat <<'EOF'
用法: ./ego.sh [命令]
  (无参数) / run        启动 EGO-Planner + Offboard 跟踪 (tmux: ego)
  dry                   仅建图/规划检查 (enable_controller:=false)
  start                 起飞并进入 EGO-Planner 跟踪模式
  land                  触发安全降落
  goal <x> <y> [z]      发送 /goal_pose (world ENU, 默认 z=1.0)
  rec [tag]             开始录包 (保存到 ~/bags/ego_flight_<tag|时间>)
  rec stop              停止录包 (发送 Ctrl-C 保存 metadata.yaml)
  stop                  停止所有节点与录包并关闭 tmux 会话
  help                  显示本帮助
EOF
}

start_session() {
  local enable_ctrl="$1"
  if tmux has-session -t "$SESSION" 2>/dev/null; then
    echo "会话 $SESSION 已存在，直接进入。如需重启请先运行：$0 stop"
    if [ -t 1 ]; then
      exec tmux attach-session -t "$SESSION"
    fi
    return 0
  fi

  local win_planner win_bag win_cmd
  win_planner=$(tmux new-session -d -P -F '#{window_id}' -s "$SESSION" -n planner)
  tmux set-option -t "$SESSION" mouse on
  tmux set-window-option -t "$win_planner" automatic-rename off
  tmux set-window-option -t "$win_planner" allow-rename off

  win_bag=$(tmux new-window -a -P -F '#{window_id}' -t "$win_planner" -n bag)
  tmux set-window-option -t "$win_bag" automatic-rename off
  tmux set-window-option -t "$win_bag" allow-rename off

  win_cmd=$(tmux new-window -a -P -F '#{window_id}' -t "$win_bag" -n cmd)
  tmux set-window-option -t "$win_cmd" automatic-rename off
  tmux set-window-option -t "$win_cmd" allow-rename off

  tmux send-keys -t "$win_planner" -l "cd \"\$HOME\" && $ENV_CMD && ros2 launch px4_ego_bridge realworld_ego.launch.py enable_controller:=${enable_ctrl} config:=\"\$UAV_CONFIG_DIR/realworld_ego.yaml\""
  tmux send-keys -t "$win_planner" Enter

  tmux send-keys -t "$win_bag" -l "cd \"\$HOME\" && $ENV_CMD"
  tmux send-keys -t "$win_bag" Enter

  tmux send-keys -t "$win_cmd" -l "cd \"\$HOME\" && $ENV_CMD"
  tmux send-keys -t "$win_cmd" Enter

  tmux select-window -t "$win_planner"
  echo "已启动 tmux 会话 $SESSION (enable_controller:=${enable_ctrl})"
  echo "窗口: 0:planner | 1:bag | 2:cmd  (Ctrl-b 后按数字切换, Ctrl-b d 后台退出)"
  if [ -t 1 ]; then
    exec tmux attach-session -t "$SESSION"
  fi
}

cmd="${1:-run}"

case "$cmd" in
  help|-h|--help)
    print_help
    ;;
  run)
    start_session "true"
    ;;
  dry)
    start_session "false"
    ;;
  start)
    load_env
    ros2 service call /ego_offboard_tracker/start std_srvs/srv/Trigger "{}"
    ;;
  land)
    load_env
    ros2 service call /ego_offboard_tracker/land std_srvs/srv/Trigger "{}"
    ;;
  goal)
    if [ "$#" -lt 3 ] || [ "$#" -gt 4 ]; then
      echo "用法: $0 goal <x> <y> [z]" >&2
      exit 1
    fi
    gx="$2"
    gy="$3"
    gz="${4:-1.0}"
    load_env
    ros2 topic pub --once /goal_pose geometry_msgs/msg/PoseStamped "{
      header: {frame_id: 'world'},
      pose: {
        position: {x: ${gx}, y: ${gy}, z: ${gz}},
        orientation: {w: 1.0}
      }
    }"
    ;;
  rec)
    if [ "${2:-}" = "stop" ]; then
      if tmux has-session -t "$SESSION" 2>/dev/null; then
        tmux send-keys -t "$SESSION:bag" C-c 2>/dev/null || true
        echo "已向 $SESSION:bag 发送 Ctrl-C，等待数据包落盘完成"
      else
        echo "未找到运行中的 $SESSION 会话" >&2
        exit 1
      fi
    else
      mkdir -p "$HOME/bags"
      tag="${2:-$(date +%m%d_%H%M)}"
      bag_dir="$HOME/bags/ego_flight_${tag}"
      if tmux has-session -t "$SESSION" 2>/dev/null; then
        rec_cmd="ros2 bag record -s mcap -o $(printf '%q' "$bag_dir") ${TOPICS[*]}"
        tmux send-keys -t "$SESSION:bag" -l "$rec_cmd"
        tmux send-keys -t "$SESSION:bag" Enter
        echo "已在 $SESSION:bag 开始录包 -> $bag_dir (停止: $0 rec stop)"
      else
        load_env
        echo "未运行 $SESSION 会话，在前台录包 -> $bag_dir (按 Ctrl-C 停止)"
        exec ros2 bag record -s mcap -o "$bag_dir" "${TOPICS[@]}"
      fi
    fi
    ;;
  stop)
    if ! tmux has-session -t "$SESSION" 2>/dev/null; then
      echo "没有运行中的 $SESSION 会话"
      exit 0
    fi
    for w in bag cmd planner; do
      tmux send-keys -t "$SESSION:$w" C-c 2>/dev/null || true
      sleep 0.5
    done
    sleep 2
    tmux kill-session -t "$SESSION"
    echo "已停止 $SESSION 会话"
    ;;
  *)
    echo "未知命令: $cmd" >&2
    print_help >&2
    exit 1
    ;;
esac
