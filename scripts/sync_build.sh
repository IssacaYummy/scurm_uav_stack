#!/usr/bin/env bash

# 一键将自研总包 scurm_uav_stack 同步至指定无人机 (默认 SSH 别名 opi) 并远程增量编译
# 用法:
#   ./sync_build.sh                         同步 scurm_uav_stack 到 opi 并编译全部自研包
#   ./sync_build.sh --host drone1           同步到指定主机 (如 ~/.ssh/config 中的 drone1..4)
#   ./sync_build.sh --no-build              仅同步文件 (改 yaml/launch/脚本时适用)
#   ./sync_build.sh --pkgs "px4_ego_bridge" 仅远程编译指定包

set -euo pipefail

SCRIPT_DIR="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd)"
LOCAL_STACK="$(cd -- "$SCRIPT_DIR/.." && pwd)"
REMOTE_HOST="opi"
REMOTE_APP_WS="~/uav_app_ws"
REMOTE_DEPS_WS="~/uav_deps_ws"

do_build=1
custom_pkgs=""

while [ "$#" -gt 0 ]; do
  case "$1" in
    --host)
      REMOTE_HOST="$2"
      shift 2
      ;;
    --no-build)
      do_build=0
      shift
      ;;
    --pkgs)
      custom_pkgs="$2"
      shift 2
      ;;
    -h|--help)
      cat <<'EOF'
用法: sync_build.sh [--host <ssh_host>] [--no-build] [--pkgs "pkg1 pkg2"]
  --host      目标无人机 SSH 主机别名 (默认: opi，可设 drone1 / drone2 ...)
  --no-build  仅 rsync 同步 scurm_uav_stack，不执行远程编译
  --pkgs      指定远程 colcon build --packages-select 的包列表 (默认编译全部自研包)
EOF
      exit 0
      ;;
    *)
      echo "未知参数: $1" >&2
      exit 1
      ;;
  esac
done

echo "==> [1/2] 同步 scurm_uav_stack 到 ${REMOTE_HOST}:${REMOTE_APP_WS}/src/scurm_uav_stack/ ..."
ssh "$REMOTE_HOST" "mkdir -p ${REMOTE_APP_WS}/src/scurm_uav_stack"
rsync -avz --delete --exclude='.git' "${LOCAL_STACK}/" "${REMOTE_HOST}:${REMOTE_APP_WS}/src/scurm_uav_stack/"

if [ "$do_build" -eq 0 ]; then
  echo "==> 已跳过远程编译 (--no-build)。"
  exit 0
fi

build_select=""
if [ -n "$custom_pkgs" ]; then
  build_select="--packages-select ${custom_pkgs}"
fi

echo "==> [2/2] 在 ${REMOTE_HOST} 编译 uav_app_ws ${custom_pkgs:+(packages: $custom_pkgs)} ..."
ssh "$REMOTE_HOST" "bash -c 'set -e; source /opt/ros/humble/setup.bash; source ${REMOTE_DEPS_WS}/install/setup.bash; cd ${REMOTE_APP_WS} && MAKEFLAGS=-j2 colcon build ${build_select} --symlink-install --parallel-workers 1 --cmake-args -DCMAKE_BUILD_TYPE=Release'"
echo "==> 同步与远程编译完成。"
