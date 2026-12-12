#!/usr/bin/env bash
# Launch shell_urban_simulator + SLAM stack (sensor_fusion + mapper) in a ROS 2 Jazzy Docker environment.
#
# Works BOTH ways automatically:
#   1. Run on your HOST machine (no ROS needed on host):
#        Starts the simulator Docker container (unless --no-sim) and runs this
#        script inside the `slam-jazzy` Docker container with --net=host + X11.
#   2. Run INSIDE an already-started Jazzy Docker container:
#        Installs any missing Jazzy apt deps, builds into isolated build/jazzy &
#        install/jazzy folders, waits for simulator topics, and launches SLAM.
#
# Usage:
#   ./scripts/run_slam_sim_jazzy.sh                  # Full run (host launches Docker; inside Docker runs SLAM)
#   ./scripts/run_slam_sim_jazzy.sh --no-sim         # Don't start simulator (attach to already-running sim)
#   ./scripts/run_slam_sim_jazzy.sh --no-wait        # Don't wait for /scan/points & /odom before starting SLAM
#   ./scripts/run_slam_sim_jazzy.sh --no-rviz        # Skip RViz2
#   ./scripts/run_slam_sim_jazzy.sh --install-rviz   # Also apt-install ros-jazzy-rviz2 inside container if missing
#   ./scripts/run_slam_sim_jazzy.sh --with-wheel-sim # Also build & start encoder_interface + wheel_odometry
#   ./scripts/run_slam_sim_jazzy.sh --with-backend   # Also build & start slam_backend (GTSAM)
#   ./scripts/run_slam_sim_jazzy.sh --rebuild        # Force colcon rebuild into build/jazzy & install/jazzy
#   ./scripts/run_slam_sim_jazzy.sh --skip-deps      # Skip automatic apt dependency check inside container
#
# Environment overrides:
#   DOCKER_IMAGE=slam-jazzy                 # Jazzy Docker image tag
#   SIM_DIR=/path/to/shell_urban_simulator  # Path to simulator repo (default: ../shell_urban_simulator)
#   ROS_DOMAIN_ID=0                         # DDS domain ID (must match simulator)
#   RMW_IMPLEMENTATION=rmw_cyclonedds_cpp   # DDS middleware (must match simulator)

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
SLAM_WS="$(cd "${SCRIPT_DIR}/.." && pwd)"
DEFAULT_SIM_DIR="$(cd "${SLAM_WS}/.." && pwd)/shell_urban_simulator"
SIM_DIR="${SIM_DIR:-${DEFAULT_SIM_DIR}}"
DOCKER_IMAGE="${DOCKER_IMAGE:-slam-jazzy}"
RVIZ_CONFIG="${SCRIPT_DIR}/slam_viz.rviz"

START_SIM=true
WAIT_FOR_SIM=true
START_RVIZ=true
INSTALL_RVIZ=false
WITH_WHEEL_SIM=false
WITH_BACKEND=false
FORCE_REBUILD=false
SKIP_DEPS=false
ORIG_ARGS=("$@")

for arg in "$@"; do
  case "$arg" in
    --no-sim)         START_SIM=false ;;
    --no-wait)        WAIT_FOR_SIM=false ;;
    --no-rviz)        START_RVIZ=false ;;
    --install-rviz)   INSTALL_RVIZ=true ;;
    --with-wheel-sim) WITH_WHEEL_SIM=true ;;
    --with-backend)   WITH_BACKEND=true ;;
    --rebuild)        FORCE_REBUILD=true ;;
    --skip-deps)      SKIP_DEPS=true ;;
    -h|--help)
      sed -n '2,28p' "$0"
      exit 0
      ;;
    *)
      echo "[ERROR] Unknown argument: $arg" >&2
      echo "Run '$0 --help' for usage." >&2
      exit 1
      ;;
  esac
done

IN_DOCKER=false
if [[ -f /.dockerenv ]] || grep -qaE 'docker|containerd|kubepods' /proc/1/cgroup 2>/dev/null; then
  IN_DOCKER=true
fi

# ===========================================================================
# HOST WRAPPER MODE:
# If invoked on the host (not inside Docker and no native Jazzy installed),
# optionally start the simulator Docker container and exec this script inside
# the `slam-jazzy` Docker container.
# ===========================================================================
if [[ "$IN_DOCKER" == false && ! -f /opt/ros/jazzy/setup.bash ]]; then
  if ! command -v docker >/dev/null 2>&1; then
    echo "[ERROR] Neither ROS 2 Jazzy (/opt/ros/jazzy/setup.bash) nor Docker was found." >&2
    exit 1
  fi

  # Build the slam-jazzy image automatically if it doesn't exist yet
  if ! docker image inspect "${DOCKER_IMAGE}" >/dev/null 2>&1; then
    echo "[INFO] Docker image '${DOCKER_IMAGE}' not found — building from docker/Dockerfile.jazzy..."
    docker build -f "${SLAM_WS}/docker/Dockerfile.jazzy" -t "${DOCKER_IMAGE}" "${SLAM_WS}"
  fi

  SIM_PID=""
  STARTED_DOCKER_SIM=false
  CONTAINER_NAME="slam_jazzy_sim_$$"

  host_cleanup() {
    echo ""
    echo "[INFO] Stopping Jazzy SLAM container..."
    docker rm -f "${CONTAINER_NAME}" >/dev/null 2>&1 || true
    if [[ -n "${SIM_PID}" ]] && kill -0 "${SIM_PID}" 2>/dev/null; then
      kill -INT "${SIM_PID}" 2>/dev/null || true
    fi
    if [[ "$STARTED_DOCKER_SIM" == true ]]; then
      echo "[INFO] Stopping simulator Docker container..."
      (cd "${SIM_DIR}/docker" && docker compose down) || true
    fi
  }
  trap host_cleanup INT TERM EXIT

  # Allow local X11 GUI forwarding for Gazebo & RViz2
  if [[ -n "${DISPLAY:-}" ]]; then
    xhost +local:docker >/dev/null 2>&1 || true
  fi

  if [[ "$START_SIM" == true ]]; then
    if [[ ! -d "${SIM_DIR}/docker" ]]; then
      echo "[ERROR] Simulator docker directory not found: ${SIM_DIR}/docker" >&2
      echo "        Set SIM_DIR=/path/to/shell_urban_simulator or pass --no-sim." >&2
      exit 1
    fi
    echo "[INFO] Starting shell_urban_simulator via Docker (${SIM_DIR}/docker)..."
    (cd "${SIM_DIR}/docker" && docker compose up) &
    SIM_PID=$!
    STARTED_DOCKER_SIM=true
  fi

  DOCKER_FLAGS=(
    --rm
    --name "${CONTAINER_NAME}"
    --net=host
    --ipc=host
    -e "ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-0}"
    -v "${SLAM_WS}:/workspace"
    -w /workspace
  )

  if [[ -t 0 && -t 1 ]]; then
    DOCKER_FLAGS+=(-it)
  fi

  if [[ -n "${RMW_IMPLEMENTATION:-}" ]]; then
    DOCKER_FLAGS+=(-e "RMW_IMPLEMENTATION=${RMW_IMPLEMENTATION}")
  fi

  if [[ -n "${DISPLAY:-}" ]]; then
    DOCKER_FLAGS+=(
      -e "DISPLAY=${DISPLAY}"
      -e "QT_X11_NO_MITSHM=1"
      -v /tmp/.X11-unix:/tmp/.X11-unix:rw
    )
    # Pass DRI device for hardware-accelerated RViz2 if present
    if [[ -d /dev/dri ]]; then
      DOCKER_FLAGS+=(--device=/dev/dri:/dev/dri)
    fi
  fi

  echo "[INFO] Launching ROS 2 Jazzy SLAM inside Docker image '${DOCKER_IMAGE}'..."
  # Inside the container, simulator is already managed by the host, so pass --no-sim
  docker run "${DOCKER_FLAGS[@]}" "${DOCKER_IMAGE}" \
    bash /workspace/scripts/run_slam_sim_jazzy.sh --no-sim ${ORIG_ARGS[@]+"${ORIG_ARGS[@]}"}
  exit $?
fi

# ===========================================================================
# JAZZY ENVIRONMENT MODE (inside Jazzy Docker container or native Jazzy)
# ===========================================================================
if [[ ! -f /opt/ros/jazzy/setup.bash ]]; then
  echo "[ERROR] ROS 2 Jazzy not found at /opt/ros/jazzy/setup.bash" >&2
  exit 1
fi

# ---------------------------------------------------------------------------
# 1. Check / install missing Jazzy dependencies (ros:jazzy-ros-base is minimal)
# ---------------------------------------------------------------------------
if [[ "$SKIP_DEPS" == false ]]; then
  MISSING_APT=()

  check_pkg() {
    local dpkg_name="$1"
    if ! dpkg -s "$dpkg_name" >/dev/null 2>&1; then
      MISSING_APT+=("$dpkg_name")
    fi
  }

  check_pkg libeigen3-dev
  check_pkg ros-jazzy-tf2-ros
  check_pkg ros-jazzy-tf2-geometry-msgs
  check_pkg ros-jazzy-sensor-msgs-py
  check_pkg ros-jazzy-rmw-cyclonedds-cpp
  check_pkg ros-jazzy-ament-cmake-gtest

  if [[ "$INSTALL_RVIZ" == true && "$START_RVIZ" == true ]]; then
    check_pkg ros-jazzy-rviz2
  fi

  if [[ ${#MISSING_APT[@]} -gt 0 ]]; then
    echo "[INFO] Missing Jazzy packages detected: ${MISSING_APT[*]}"
    if [[ "$(id -u)" -eq 0 ]]; then
      echo "[INFO] Installing missing Jazzy packages via apt-get..."
      apt-get update -qq
      DEBIAN_FRONTEND=noninteractive apt-get install -y -qq "${MISSING_APT[@]}"
    else
      echo "[WARN] Not running as root; install them manually with:"
      echo "         sudo apt-get update && sudo apt-get install -y ${MISSING_APT[*]}"
    fi
  fi

  if [[ "$WITH_BACKEND" == true ]]; then
    if ! python3 -c "import gtsam" >/dev/null 2>&1; then
      echo "[INFO] Installing gtsam and numpy<2 for slam_backend..."
      pip install --quiet gtsam "numpy<2" --break-system-packages --ignore-installed
    fi
  fi
fi

# ---------------------------------------------------------------------------
# 2. Source Jazzy + Build into isolated Jazzy workspace dirs
#    (keeps build/jazzy & install/jazzy separate from any Humble host build!)
# ---------------------------------------------------------------------------
JAZZY_BUILD="${SLAM_WS}/build/jazzy"
JAZZY_INSTALL="${SLAM_WS}/install/jazzy"
JAZZY_LOG="${SLAM_WS}/log/jazzy"

PKGS_TO_BUILD=(slam_interfaces slam_sensor_fusion slam_mapper)
if [[ "$WITH_WHEEL_SIM" == true ]]; then
  PKGS_TO_BUILD+=(encoder_interface wheel_odometry)
fi
if [[ "$WITH_BACKEND" == true ]]; then
  PKGS_TO_BUILD+=(slam_backend)
fi

# shellcheck disable=SC1091
set +u
source /opt/ros/jazzy/setup.bash

NEED_BUILD="$FORCE_REBUILD"
if [[ ! -f "${JAZZY_INSTALL}/setup.bash" ]]; then
  NEED_BUILD=true
else
  for pkg in "${PKGS_TO_BUILD[@]}"; do
    if [[ ! -d "${JAZZY_INSTALL}/${pkg}" ]]; then
      NEED_BUILD=true
      break
    fi
  done
fi

if [[ "$NEED_BUILD" == true ]]; then
  echo "[INFO] Building Jazzy packages (${PKGS_TO_BUILD[*]}) into build/jazzy & install/jazzy..."
  (
    cd "${SLAM_WS}"
    colcon --log-base "${JAZZY_LOG}" build \
      --build-base "${JAZZY_BUILD}" \
      --install-base "${JAZZY_INSTALL}" \
      --symlink-install \
      --packages-select "${PKGS_TO_BUILD[@]}"
  )
fi

# shellcheck disable=SC1091
source "${JAZZY_INSTALL}/setup.bash"
set -u

# ---------------------------------------------------------------------------
# 3. DDS / RMW Configuration (match shell_urban_simulator Docker container)
# ---------------------------------------------------------------------------
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"
if ros2 pkg prefix rmw_cyclonedds_cpp >/dev/null 2>&1; then
  export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_cyclonedds_cpp}"
else
  export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp}"
  echo "[WARN] ros-jazzy-rmw-cyclonedds-cpp not installed; using ${RMW_IMPLEMENTATION}."
  echo "       If simulator topics don't appear, install it with:"
  echo "         apt-get update && apt-get install -y ros-jazzy-rmw-cyclonedds-cpp"
fi
echo "[INFO] ROS_DISTRO=${ROS_DISTRO:-jazzy} | ROS_DOMAIN_ID=${ROS_DOMAIN_ID} | RMW_IMPLEMENTATION=${RMW_IMPLEMENTATION}"

# ---------------------------------------------------------------------------
# 4. Clean shutdown handler
# ---------------------------------------------------------------------------
PIDS=()

cleanup() {
  echo ""
  echo "[INFO] Shutting down Jazzy SLAM nodes..."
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
}
trap cleanup INT TERM EXIT

# ---------------------------------------------------------------------------
# 5. Wait for Simulator Topics (running in host/companion Docker container)
# ---------------------------------------------------------------------------
if [[ "$WAIT_FOR_SIM" == true ]]; then
  echo "[INFO] Waiting for simulator topics (/scan/points & /odom)..."
  echo "       (Start shell_urban_simulator on the host if not already running; pass --no-wait to skip)"
  for i in $(seq 1 45); do
    TOPICS="$(ros2 topic list 2>/dev/null || true)"
    if grep -qx "/scan/points" <<<"$TOPICS" && grep -qx "/odom" <<<"$TOPICS"; then
      echo "[INFO] Simulator topics detected! (${i}s)"
      break
    fi
    if [[ "$i" -eq 45 ]]; then
      echo "[WARN] Timed out waiting for /scan/points & /odom — starting SLAM nodes anyway."
      echo "       Check that the simulator uses --net=host, ROS_DOMAIN_ID=${ROS_DOMAIN_ID}, and RMW_IMPLEMENTATION=${RMW_IMPLEMENTATION}."
    fi
    sleep 1
  done
fi

# ---------------------------------------------------------------------------
# 6. Start SLAM Nodes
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

if [[ "$WITH_BACKEND" == true ]]; then
  sleep 1
  echo "[INFO] Starting slam_backend (/slam/odometry/filtered -> /optimized_path)..."
  ros2 run slam_backend slam_backend_node --ros-args -p use_sim_time:=true &
  PIDS+=($!)
fi

# ---------------------------------------------------------------------------
# 7. Start RViz2 (only if installed and DISPLAY is available)
# ---------------------------------------------------------------------------
if [[ "$START_RVIZ" == true ]]; then
  if ! command -v rviz2 >/dev/null 2>&1; then
    echo "[INFO] rviz2 is not installed in this container — skipping RViz2."
    echo "       Re-run with --install-rviz (with X11 forwarding) or run RViz2 on the host."
  elif [[ -z "${DISPLAY:-}" ]]; then
    echo "[INFO] DISPLAY is not set — skipping RViz2 (pass -e DISPLAY -v /tmp/.X11-unix:/tmp/.X11-unix to docker run)."
  else
    sleep 1
    echo "[INFO] Starting RViz2 with ${RVIZ_CONFIG}..."
    rviz2 -d "${RVIZ_CONFIG}" --ros-args -p use_sim_time:=true &
    PIDS+=($!)
  fi
fi

echo ""
echo "=================================================================="
echo "  ROS 2 Jazzy SLAM stack is running!"
echo "  Drive the car from another terminal with:"
echo "    ros2 run teleop_twist_keyboard teleop_twist_keyboard"
echo "  Inspect topics from another container terminal:"
echo "    source ${JAZZY_INSTALL}/setup.bash && ros2 topic list"
echo "  Press Ctrl+C here to stop all SLAM nodes cleanly."
echo "=================================================================="
echo ""

wait
