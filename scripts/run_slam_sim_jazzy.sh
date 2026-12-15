#!/usr/bin/env bash
# Launch shell_urban_simulator + SLAM stack (sensor_fusion + mapper) in a ROS 2 Docker environment.

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
SLAM_WS="$(cd "${SCRIPT_DIR}/.." && pwd)"
DEFAULT_SIM_DIR="$(cd "${SLAM_WS}/.." && pwd)/shell_urban_simulator"
SIM_DIR="${SIM_DIR:-${DEFAULT_SIM_DIR}}"

# Detect ROS Distro if not set
if [[ -z "${ROS_DISTRO:-}" ]]; then
  if [[ -f /opt/ros/jazzy/setup.bash ]]; then
    export ROS_DISTRO="jazzy"
  elif [[ -f /opt/ros/humble/setup.bash ]]; then
    export ROS_DISTRO="humble"
  else
    export ROS_DISTRO="jazzy" # fallback
  fi
fi

DOCKER_IMAGE="${DOCKER_IMAGE:-slam-${ROS_DISTRO}}"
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
# ===========================================================================
if [[ "$IN_DOCKER" == false ]]; then
  if ! command -v docker >/dev/null 2>&1; then
    echo "[ERROR] Neither ROS 2 ${ROS_DISTRO} nor Docker was found." >&2
    exit 1
  fi

  if ! docker image inspect "${DOCKER_IMAGE}" >/dev/null 2>&1; then
    echo "[INFO] Docker image '${DOCKER_IMAGE}' not found — building from docker/Dockerfile.${ROS_DISTRO}..."
    docker build -f "${SLAM_WS}/docker/Dockerfile.${ROS_DISTRO}" -t "${DOCKER_IMAGE}" "${SLAM_WS}"
  fi

  SIM_PID=""
  STARTED_DOCKER_SIM=false
  CONTAINER_NAME="slam_jazzy_sim_$$"

  host_cleanup() {
    echo ""
    echo "[INFO] Stopping SLAM container..."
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


  if [[ -n "${DISPLAY:-}" ]]; then
    DOCKER_FLAGS+=(
      -e "DISPLAY=${DISPLAY}"
      -e "QT_X11_NO_MITSHM=1"
      -v /tmp/.X11-unix:/tmp/.X11-unix:rw
    )
    if [[ -d /dev/dri ]]; then
      DOCKER_FLAGS+=(--device=/dev/dri:/dev/dri)
    fi
  fi

  echo "[INFO] Launching ROS 2 ${ROS_DISTRO} SLAM inside Docker image '${DOCKER_IMAGE}'..."
  docker run "${DOCKER_FLAGS[@]}" "${DOCKER_IMAGE}" \
    bash /workspace/scripts/run_slam_sim_jazzy.sh --no-sim ${ORIG_ARGS[@]+"${ORIG_ARGS[@]}"}
  exit $?
fi

# ===========================================================================
# DOCKER ENVIRONMENT MODE
# ===========================================================================
if [[ ! -f /opt/ros/${ROS_DISTRO}/setup.bash ]]; then
  echo "[ERROR] ROS 2 ${ROS_DISTRO} not found at /opt/ros/${ROS_DISTRO}/setup.bash" >&2
  exit 1
fi

if [[ "$SKIP_DEPS" == false ]]; then
  MISSING_APT=()
  check_pkg() {
    local dpkg_name="$1"
    if ! dpkg -s "$dpkg_name" >/dev/null 2>&1; then
      MISSING_APT+=("$dpkg_name")
    fi
  }

  check_pkg libeigen3-dev
  check_pkg ros-${ROS_DISTRO}-tf2-ros
  check_pkg ros-${ROS_DISTRO}-tf2-geometry-msgs
  check_pkg ros-${ROS_DISTRO}-sensor-msgs-py
  check_pkg ros-${ROS_DISTRO}-rmw-cyclonedds-cpp
  check_pkg ros-${ROS_DISTRO}-ament-cmake-gtest

  if [[ "$INSTALL_RVIZ" == true && "$START_RVIZ" == true ]]; then
    check_pkg ros-${ROS_DISTRO}-rviz2
  fi

  if [[ ${#MISSING_APT[@]} -gt 0 ]]; then
    echo "[INFO] Missing packages detected: ${MISSING_APT[*]}"
    if [[ "$(id -u)" -eq 0 ]]; then
      echo "[INFO] Installing missing packages via apt-get..."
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

# Use ROS_DISTRO for isolated build folders
BUILD_DIR="${SLAM_WS}/build/${ROS_DISTRO}"
INSTALL_DIR="${SLAM_WS}/install/${ROS_DISTRO}"
LOG_DIR="${SLAM_WS}/log/${ROS_DISTRO}"

PKGS_TO_BUILD=(slam_interfaces slam_sensor_fusion slam_mapper lidar_odometry)
if [[ "$WITH_WHEEL_SIM" == true ]]; then
  PKGS_TO_BUILD+=(encoder_interface wheel_odometry)
fi
if [[ "$WITH_BACKEND" == true ]]; then
  PKGS_TO_BUILD+=(slam_backend stereo_frontend)
fi

# shellcheck disable=SC1091
set +u
source /opt/ros/${ROS_DISTRO}/setup.bash

NEED_BUILD="$FORCE_REBUILD"
if [[ ! -f "${INSTALL_DIR}/setup.bash" ]]; then
  NEED_BUILD=true
else
  for pkg in "${PKGS_TO_BUILD[@]}"; do
    if [[ ! -d "${INSTALL_DIR}/${pkg}" ]]; then
      NEED_BUILD=true
      break
    fi
  done
fi

if [[ "$NEED_BUILD" == true ]]; then
  echo "[INFO] Building packages (${PKGS_TO_BUILD[*]}) into build/${ROS_DISTRO} & install/${ROS_DISTRO}..."
  (
    cd "${SLAM_WS}"
    colcon --log-base "${LOG_DIR}" build \
      --build-base "${BUILD_DIR}" \
      --install-base "${INSTALL_DIR}" \
      --symlink-install \
      --packages-select "${PKGS_TO_BUILD[@]}"
  )
fi

# shellcheck disable=SC1091
source "${INSTALL_DIR}/setup.bash"
set -u

# DDS / RMW Configuration
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-0}"
unset RMW_IMPLEMENTATION
if ros2 pkg prefix rmw_cyclonedds_cpp >/dev/null 2>&1; then
  export RMW_IMPLEMENTATION="rmw_cyclonedds_cpp"
else
  export RMW_IMPLEMENTATION="rmw_fastrtps_cpp"
  echo "[WARN] CycloneDDS not installed; using ${RMW_IMPLEMENTATION}."
fi
echo "[INFO] ROS_DISTRO=${ROS_DISTRO} | ROS_DOMAIN_ID=${ROS_DOMAIN_ID} | RMW_IMPLEMENTATION=${RMW_IMPLEMENTATION}"

PIDS=()
cleanup() {
  echo ""
  echo "[INFO] Shutting down SLAM nodes..."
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

if [[ "$WAIT_FOR_SIM" == true ]]; then
  echo "[INFO] Waiting for simulator topics (/scan/points & /odom)..."
  for i in $(seq 1 120); do
    TOPICS="$(ros2 topic list 2>/dev/null || true)"
    if grep -qx "/scan/points" <<<"$TOPICS" && grep -qx "/odom" <<<"$TOPICS"; then
      echo "[INFO] Simulator topics detected! (${i}s)"
      break
    fi
    if [[ "$i" -eq 120 ]]; then
      echo "[WARN] Timed out waiting for /scan/points & /odom — starting SLAM nodes anyway."
    fi
    sleep 1
  done
fi

if [[ "$WITH_WHEEL_SIM" == true ]]; then
  echo "[INFO] Starting encoder_interface & wheel_odometry..."
  ros2 launch encoder_interface encoder.launch.py &
  PIDS+=($!)
  ros2 launch wheel_odometry wheel_odometry.launch.py &
  PIDS+=($!)
fi


echo "[INFO] Starting lidar_odometry..."
ros2 run lidar_odometry lidar_odom_node --ros-args \
  -p input_topic:=/scan/points \
  -p output_topic:=/lidar_odom \
  -p odom_frame:=odom \
  -p sensor_frame:=velodyne_link \
  -p use_sim_time:=true &
PIDS+=($!)

echo "[INFO] Starting slam_sensor_fusion..."
ros2 launch slam_sensor_fusion sensor_fusion.launch.py use_sim_time:=true &
PIDS+=($!)

sleep 1

echo "[INFO] Starting slam_mapper..."
ros2 launch slam_mapper mapper.launch.py use_sim_time:=true &
PIDS+=($!)

if [[ "$WITH_BACKEND" == true ]]; then
  sleep 1
  echo "[INFO] Starting slam_backend..."
  ros2 run slam_backend slam_backend_node --ros-args -p use_sim_time:=true &
  PIDS+=($!)
  
  echo "[INFO] Starting stereo_frontend..."
  ros2 run stereo_frontend visual_keyframe_node --ros-args -p use_sim_time:=true &
  PIDS+=($!)
fi

if [[ "$START_RVIZ" == true ]]; then
  if ! command -v rviz2 >/dev/null 2>&1; then
    echo "[INFO] rviz2 is not installed — skipping RViz2."
  elif [[ -z "${DISPLAY:-}" ]]; then
    echo "[INFO] DISPLAY is not set — skipping RViz2."
  else
    sleep 1
    echo "[INFO] Starting RViz2..."
    rviz2 -d "${RVIZ_CONFIG}" --ros-args -p use_sim_time:=true &
    PIDS+=($!)
  fi
fi

echo ""
echo "=================================================================="
echo "  ROS 2 ${ROS_DISTRO} SLAM stack is running!"
echo "  Press Ctrl+C here to stop all SLAM nodes cleanly."
echo "=================================================================="
echo ""

wait