#!/usr/bin/env bash
# Launch shell_urban_simulator + SLAM stack (sensor_fusion + mapper) + RViz2.
#
# Usage:
#   ./scripts/run_slam_sim.sh                  # Launch Docker simulator + SLAM + RViz2
#   ./scripts/run_slam_sim.sh --no-sim         # Attach to an already-running simulator
#   ./scripts/run_slam_sim.sh --native         # Launch simulator natively (requires ros-humble-ros-gz-sim)
#   ./scripts/run_slam_sim.sh --with-wheel-sim # Also start encoder_interface + wheel_odometry
#   ./scripts/run_slam_sim.sh --no-rviz        # Skip RViz2

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
SLAM_WS="$(cd "${SCRIPT_DIR}/.." && pwd)"
SIM_DIR="${SIM_DIR:-/media/re-l/PATHOS-II/Racing team/shell_urban_simulator}"
RVIZ_CONFIG="${SCRIPT_DIR}/slam_viz.rviz"

START_SIM=true
SIM_MODE="docker"
START_RVIZ=true
WITH_WHEEL_SIM=false

for arg in "$@"; do
  case "$arg" in
    --no-sim)         START_SIM=false ;;
    --native)         SIM_MODE="native" ;;
    --docker)         SIM_MODE="docker" ;;
    --no-rviz)        START_RVIZ=false ;;
    --with-wheel-sim) WITH_WHEEL_SIM=true ;;
    -h|--help)
      sed -n '2,10p' "$0"
      exit 0
      ;;
    *)
      echo "Unknown argument: $arg" >&2
      exit 1
      ;;
  esac
done

# ---------------------------------------------------------------------------
# Environment setup
# ---------------------------------------------------------------------------
if [[ ! -f /opt/ros/humble/setup.bash ]]; then
  echo "[ERROR] ROS 2 Humble not found at /opt/ros/humble/setup.bash" >&2
  exit 1
fi

# shellcheck disable=SC1091
set +u
source /opt/ros/humble/setup.bash

if [[ ! -f "${SLAM_WS}/install/setup.bash" ]]; then
  echo "[INFO] SLAM workspace not built yet — building now..."
  (cd "${SLAM_WS}" && colcon build --symlink-install)
fi
# shellcheck disable=SC1091
source "${SLAM_WS}/install/setup.bash"
set -u

# Match CycloneDDS if installed (recommended by shell_urban_simulator README)
if ros2 pkg prefix rmw_cyclonedds_cpp >/dev/null 2>&1; then
  export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_cyclonedds_cpp}"
else
  export RMW_IMPLEMENTATION="rmw_fastrtps_cpp"
  echo "[WARN] ros-humble-rmw-cyclonedds-cpp not installed; using rmw_fastrtps_cpp."
  echo "       If the Docker simulator topics don't appear, install it with:"
  echo "         sudo apt install ros-humble-rmw-cyclonedds-cpp"
fi
echo "[INFO] RMW_IMPLEMENTATION=${RMW_IMPLEMENTATION}"

# ---------------------------------------------------------------------------
# Clean shutdown handler
# ---------------------------------------------------------------------------
PIDS=()
STARTED_DOCKER_SIM=false

cleanup() {
  echo ""
  echo "[INFO] Shutting down SLAM nodes & RViz2..."
  for pid in "${PIDS[@]:-}"; do
    if kill -0 "$pid" 2>/dev/null; then
      kill -INT "$pid" 2>/dev/null || true
    fi
  done
  sleep 1
  for pid in "${PIDS[@]:-}"; do
    if kill -0 "$pid" 2>/dev/null; then
      kill -TERM "$pid" 2>/dev/null || true
    fi
  done
  if [[ "$STARTED_DOCKER_SIM" == true ]]; then
    echo "[INFO] Stopping simulator Docker container..."
    (cd "${SIM_DIR}/docker" && docker compose down) || true
  fi
}
trap cleanup INT TERM EXIT

# ---------------------------------------------------------------------------
# 1. Start Simulator
# ---------------------------------------------------------------------------
if [[ "$START_SIM" == true ]]; then
  if [[ ! -d "${SIM_DIR}" ]]; then
    echo "[ERROR] Simulator directory not found: ${SIM_DIR}" >&2
    exit 1
  fi

  if [[ "$SIM_MODE" == "docker" ]]; then
    echo "[INFO] Starting shell_urban_simulator via Docker..."
    xhost +local:docker >/dev/null 2>&1 || true
    (cd "${SIM_DIR}/docker" && docker compose up) &
    PIDS+=($!)
    STARTED_DOCKER_SIM=true
  else
    echo "[INFO] Starting shell_urban_simulator natively..."
    if [[ ! -f "${SIM_DIR}/install/setup.bash" ]]; then
      echo "[ERROR] Native simulator not built at ${SIM_DIR}/install/setup.bash" >&2
      exit 1
    fi
    (
      # shellcheck disable=SC1091
      set +u
      source "${SIM_DIR}/install/setup.bash"
      set -u
      ros2 launch shell_car_model gz_simulator_launch.py
    ) &
    PIDS+=($!)
  fi

  echo "[INFO] Waiting for simulator topics (/scan/points & /odom)..."
  for i in $(seq 1 45); do
    TOPICS="$(ros2 topic list 2>/dev/null || true)"
    if grep -qx "/scan/points" <<<"$TOPICS" && grep -qx "/odom" <<<"$TOPICS"; then
      echo "[INFO] Simulator topics detected! (${i}s)"
      break
    fi
    if [[ "$i" -eq 45 ]]; then
      echo "[WARN] Timed out waiting for /scan/points & /odom — starting SLAM nodes anyway."
    fi
    sleep 1
  done
fi

# ---------------------------------------------------------------------------
# 2. Start SLAM Nodes
# ---------------------------------------------------------------------------
if [[ "$WITH_WHEEL_SIM" == true ]]; then
  echo "[INFO] Starting encoder_interface & wheel_odometry..."
  ros2 launch encoder_interface encoder.launch.py &
  PIDS+=($!)
  ros2 launch wheel_odometry wheel_odometry.launch.py &
  PIDS+=($!)
fi

echo "[INFO] Starting slam_sensor_fusion (fusing Gazebo /imu + /odom -> /slam/odometry/filtered)..."
ros2 launch slam_sensor_fusion sensor_fusion.launch.py use_sim_time:=true &
PIDS+=($!)

sleep 1

echo "[INFO] Starting slam_mapper (/scan/points + /slam/odometry/filtered -> /map)..."
ros2 launch slam_mapper mapper.launch.py use_sim_time:=true &
PIDS+=($!)

# ---------------------------------------------------------------------------
# 3. Start RViz2
# ---------------------------------------------------------------------------
if [[ "$START_RVIZ" == true ]]; then
  sleep 1
  echo "[INFO] Starting RViz2 with ${RVIZ_CONFIG}..."
  rviz2 -d "${RVIZ_CONFIG}" --ros-args -p use_sim_time:=true &
  PIDS+=($!)
fi

echo ""
echo "=================================================================="
echo "  SLAM + Simulator + RViz2 is running!"
echo "  Drive the car from another terminal with:"
echo "    ros2 run teleop_twist_keyboard teleop_twist_keyboard"
echo "  Save the finished map with:"
echo "    ros2 run nav2_map_server map_saver_cli -f track_map"
echo "  Press Ctrl+C here to stop everything cleanly."
echo "=================================================================="
echo ""

wait
