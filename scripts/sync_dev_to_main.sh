#!/usr/bin/env bash
# Sync shared non-simulation packages, model assets, and frontend modules from dev -> main.
set -euo pipefail

DEV_REPO="${DEV_REPO:-/home/ly/robot2-dev}"
MAIN_REPO="${MAIN_REPO:-/home/ly/robot2-main}"
DRY_RUN=false
NO_BUILD=false

for arg in "$@"; do
  case "$arg" in
    --dry-run|-n) DRY_RUN=true ;;
    --no-build) NO_BUILD=true ;;
    --help|-h)
      echo "Usage: $0 [--dry-run|-n] [--no-build]"
      exit 0
      ;;
    *)
      echo "Unknown option: $arg" >&2
      exit 1
      ;;
  esac
done

RSYNC_OPTS=(-az --delete --itemize-changes --exclude='.git/' --exclude='__pycache__/' --exclude='.pytest_cache/' --exclude='*.pyc' --exclude='node_modules/')
if $DRY_RUN; then
  RSYNC_OPTS+=(-n)
fi

DEV_SRC="$DEV_REPO/ros2_ws/src"
MAIN_SRC="$MAIN_REPO/ros2_ws/src"

if [[ ! -d "$MAIN_REPO/.git" && ! -f "$MAIN_REPO/.git" ]]; then
  echo "Error: MAIN_REPO is not a git repository: $MAIN_REPO" >&2
  exit 1
fi
if ! $DRY_RUN && ! git -C "$MAIN_REPO" diff --quiet; then
  echo "Error: MAIN_REPO has uncommitted tracked changes; commit or stash first: $MAIN_REPO" >&2
  exit 1
fi

echo "=== Syncing shared packages: $DEV_SRC -> $MAIN_SRC ==="
rsync "${RSYNC_OPTS[@]}" "$DEV_REPO/AGENTS.md" "$MAIN_REPO/AGENTS.md"
rsync "${RSYNC_OPTS[@]}" "$DEV_SRC/bench_msgs/" "$MAIN_SRC/bench_msgs/"
rsync "${RSYNC_OPTS[@]}" "$DEV_SRC/firmware_msgs/" "$MAIN_SRC/firmware_msgs/"
rsync "${RSYNC_OPTS[@]}" "$DEV_SRC/micro_ros_msgs/" "$MAIN_SRC/micro_ros_msgs/"
rsync "${RSYNC_OPTS[@]}" \
  --exclude='tools/' \
  --exclude='test/' \
  "$DEV_SRC/micro_ros_agent/" "$MAIN_SRC/micro_ros_agent/"
rsync "${RSYNC_OPTS[@]}" "$DEV_SRC/motor_hardware_interface/" "$MAIN_SRC/motor_hardware_interface/"
rsync "${RSYNC_OPTS[@]}" "$DEV_SRC/robot_dynamics/" "$MAIN_SRC/robot_dynamics/"
rsync "${RSYNC_OPTS[@]}" "$DEV_SRC/robot_bringup/action_player/" "$MAIN_SRC/robot_bringup/action_player/"
rsync "${RSYNC_OPTS[@]}" "$DEV_SRC/robot_bringup/neck_controller/" "$MAIN_SRC/robot_bringup/neck_controller/"
if [[ -d "$DEV_SRC/robot_bringup/test/neck" ]]; then
  rsync "${RSYNC_OPTS[@]}" "$DEV_SRC/robot_bringup/test/neck/" "$MAIN_SRC/robot_bringup/test/neck/"
fi
if [[ -f "$DEV_SRC/robot_bringup/README.md" ]]; then
  rsync "${RSYNC_OPTS[@]}" "$DEV_SRC/robot_bringup/README.md" "$MAIN_SRC/robot_bringup/README.md"
fi
if [[ -f "$DEV_SRC/web_host/README.md" ]]; then
  rsync "${RSYNC_OPTS[@]}" "$DEV_SRC/web_host/README.md" "$MAIN_SRC/web_host/README.md"
fi
JOINTS_XLSX="$DEV_REPO/docs/机器人37自由度_关节命名与正方向.xlsx"
if [[ -f "$JOINTS_XLSX" ]]; then
  rsync "${RSYNC_OPTS[@]}" "$JOINTS_XLSX" "$MAIN_REPO/docs/机器人37自由度_关节命名与正方向.xlsx"
fi
rsync "${RSYNC_OPTS[@]}" \
  --exclude='robot_transmission/mujoco_positions.py' \
  --exclude='test/test_mujoco_joint_aliases.py' \
  "$DEV_SRC/robot_transmission/" "$MAIN_SRC/robot_transmission/"
rsync "${RSYNC_OPTS[@]}" "$DEV_SRC/bvh_broadcaster/" "$MAIN_SRC/bvh_broadcaster/"
rsync "${RSYNC_OPTS[@]}" "$DEV_SRC/robot_description/config/" "$MAIN_SRC/robot_description/config/"
if [[ -f "$DEV_SRC/robot_description/README.md" ]]; then
  rsync "${RSYNC_OPTS[@]}" "$DEV_SRC/robot_description/README.md" "$MAIN_SRC/robot_description/README.md"
fi
for model_name in robot2; do
  if [[ -d "$DEV_SRC/robot_description/models/$model_name" ]]; then
    rsync "${RSYNC_OPTS[@]}" \
      --exclude='mujoco/' \
      --exclude='cad/' \
      --exclude='tools/' \
      --exclude='*.hil.*' \
      --exclude='*.simulation.*' \
      --exclude='*.180deg.*' \
      --exclude='*.standalone.urdf' \
      --exclude='config/simulation_limits.yaml' \
      --exclude='config/simulation_topology.yaml' \
      "$DEV_SRC/robot_description/models/$model_name/" "$MAIN_SRC/robot_description/models/$model_name/"
  fi
done

echo "=== Syncing shared web_host backend & frontend modules ==="
rsync "${RSYNC_OPTS[@]}" "$DEV_SRC/web_host/web_host/" "$MAIN_SRC/web_host/web_host/"
for sub in api stores styles core renderers; do
  rsync "${RSYNC_OPTS[@]}" "$DEV_SRC/web_host/frontend/src/$sub/" "$MAIN_SRC/web_host/frontend/src/$sub/"
done
for f in style.css main.ts runtime.ts contracts.ts; do
  if [[ -f "$DEV_SRC/web_host/frontend/src/$f" ]]; then
    rsync "${RSYNC_OPTS[@]}" "$DEV_SRC/web_host/frontend/src/$f" "$MAIN_SRC/web_host/frontend/src/$f"
  fi
done
rsync "${RSYNC_OPTS[@]}" \
  --exclude='SimWorkbench.vue' \
  --exclude='MotionWorkbench.vue' \
  "$DEV_SRC/web_host/frontend/src/components/" "$MAIN_SRC/web_host/frontend/src/components/"

echo "=== Checking intentionally board-divergent files ==="
DIVERGENT=(
  "ros2_ws/src/web_host/frontend/src/App.vue"
  "ros2_ws/src/web_host/frontend/src/components/MotionWorkbench.vue"
  "ros2_ws/src/robot_bringup/bench_manager/node.py"
  "ros2_ws/src/robot_bringup/bench_manager/feedback_manager.py"
  "ros2_ws/src/robot_bringup/launch/bench.launch.py"
  "README.md"
  "docs/README.md"
)
for rel in "${DIVERGENT[@]}"; do
  if [[ -f "$DEV_REPO/$rel" && -f "$MAIN_REPO/$rel" && "$DEV_REPO/$rel" -nt "$MAIN_REPO/$rel" ]]; then
    echo "  [NOTICE] dev is newer than main: $rel (review manually if non-sim changes were made)"
  fi
done

if ! $DRY_RUN && ! $NO_BUILD; then
  echo "=== Building main frontend ==="
  (cd "$MAIN_SRC/web_host/frontend" && npm run build)
fi
echo "=== main git status ==="
git -C "$MAIN_REPO" status --short | head -n 40
echo "Done. Next: review diff in $MAIN_REPO, then git commit && git push."
