#!/usr/bin/env bash

# 一键初始化单台无人机机载板 (Orange Pi)：配置 DRONE_ID、~/.bashrc 自动环境与快捷命令
# 用法: ./setup_drone.sh <ssh_host> <drone_id>
# 示例: ./setup_drone.sh opi drone_testbed

set -euo pipefail

REMOTE_HOST="${1:-opi}"
DRONE_ID_VAL="${2:-drone_testbed}"

echo "==> 正在配置目标机载板 ${REMOTE_HOST} (DRONE_ID=${DRONE_ID_VAL}) ..."
ssh "$REMOTE_HOST" "mkdir -p ~/uav_deps_ws/src ~/uav_app_ws/src ~/bags"

ssh "$REMOTE_HOST" "bash -s" -- "$DRONE_ID_VAL" <<'REMOTE_EOF'
set -euo pipefail
DRONE_ID_VAL="$1"
BASHRC="$HOME/.bashrc"
touch "$BASHRC"

# 移除旧块后重新写入，保持幂等
if grep -q '# >>> SCURM UAV environment >>>' "$BASHRC"; then
  sed -i '/# >>> SCURM UAV environment >>>/,/# <<< SCURM UAV environment <<</d' "$BASHRC"
fi

if [ -s "$BASHRC" ] && [ -n "$(tail -c 1 "$BASHRC")" ]; then
  printf '\n' >> "$BASHRC"
fi

cat >> "$BASHRC" <<EOF
# >>> SCURM UAV environment >>>
export DRONE_ID="${DRONE_ID_VAL}"
if [ -f "\$HOME/uav_app_ws/src/scurm_uav_stack/scripts/env.sh" ]; then
    source "\$HOME/uav_app_ws/src/scurm_uav_stack/scripts/env.sh"
fi
alias uav-vio='\$HOME/uav_app_ws/src/scurm_uav_stack/scripts/openvins.sh'
alias ego='\$HOME/uav_app_ws/src/scurm_uav_stack/scripts/ego.sh'
alias ego-start='\$HOME/uav_app_ws/src/scurm_uav_stack/scripts/ego.sh start'
alias ego-land='\$HOME/uav_app_ws/src/scurm_uav_stack/scripts/ego.sh land'
alias ego-goal='\$HOME/uav_app_ws/src/scurm_uav_stack/scripts/ego.sh goal'
alias ego-rec='\$HOME/uav_app_ws/src/scurm_uav_stack/scripts/ego.sh rec'
alias ego-stop='\$HOME/uav_app_ws/src/scurm_uav_stack/scripts/ego.sh stop'
# <<< SCURM UAV environment <<<
EOF
echo "已写入 SCURM UAV 环境配置 (DRONE_ID=${DRONE_ID_VAL}) 到 ~/.bashrc"
REMOTE_EOF
