#!/usr/bin/env bash
# 小车上使用：一键增量编译 + 启动导航系统（含 RViz 实时显示）
#
# 用法：
#   ./scripts/run_car.sh                 # 增量编译 path_planning/go_go_go/nav_bringup 后启动（含 RViz）
#   ./scripts/run_car.sh --no-build      # 跳过编译直接启动
#   ./scripts/run_car.sh rviz:=false     # 不启动 RViz（仅启动节点）
#   ./scripts/run_car.sh --no-build rviz:=false
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_DIR="$(cd "${SCRIPT_DIR}/.." && pwd)"

# 自动检测车上已安装的 ROS2 发行版（优先 humble，其次 jazzy）
if [ -f /opt/ros/humble/setup.bash ]; then
  ROS_DISTRO_HERE="humble"
elif [ -f /opt/ros/jazzy/setup.bash ]; then
  ROS_DISTRO_HERE="jazzy"
else
  echo "[run_car] 未找到 /opt/ros/humble 或 /opt/ros/jazzy，请先安装 ROS2" >&2
  exit 1
fi
# shellcheck disable=SC1090
source "/opt/ros/${ROS_DISTRO_HERE}/setup.bash"
echo "[run_car] ROS2 发行版: ${ROS_DISTRO_HERE}"

BUILD=1
if [ "${1:-}" = "--no-build" ]; then
  BUILD=0
  shift
fi

cd "${REPO_DIR}"

if [ "${BUILD}" = "1" ]; then
  echo "[run_car] 开始增量编译 path_planning / go_go_go / nav_bringup ..."
  colcon build --packages-select path_planning go_go_go nav_bringup
fi

# shellcheck disable=SC1091
source "${REPO_DIR}/install/setup.bash"

LOG_DIR="${HOME}/nav_test_logs/$(date +%Y%m%d_%H%M%S)"
mkdir -p "${LOG_DIR}"
echo "[run_car] 启动导航系统（RViz 默认开启）..."
echo "[run_car] 运行日志: ${LOG_DIR}/launch.log"

# 同时输出到终端和日志文件（pipefail 保证 ros2 launch 的退出码能传回）
ros2 launch nav_bringup start.launch.py "$@" 2>&1 | tee "${LOG_DIR}/launch.log"
