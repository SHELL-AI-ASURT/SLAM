#!/usr/bin/env bash

# 1. Detect the OS Version and set the correct Docker image
if grep -q "24.04" /etc/os-release; then
    export ROS_DISTRO=jazzy
    export DOCKER_IMAGE=slam-jazzy
elif grep -q "22.04" /etc/os-release; then
    export ROS_DISTRO=humble
    export DOCKER_IMAGE=slam-humble
else
    echo "[ERROR] Unsupported Ubuntu version. Please use 22.04 or 24.04."
    exit 1
fi

# 2. Build/update the Docker image (Docker reuses cached layers)
echo "[INFO] Building/updating Docker image '${DOCKER_IMAGE}'..."
docker build -f "docker/Dockerfile.${ROS_DISTRO}" -t "${DOCKER_IMAGE}" . || exit 1

echo "======================================================"
echo " Starting Gazebo Simulator + SLAM Stack (${ROS_DISTRO})..."
echo "======================================================"

# 3. Allow X11 Display Authorization (CRUCIAL)
xhost +local:docker >/dev/null 2>&1 || true

# 4. Start the Gazebo Simulator explicitly
echo "[INFO] Starting Gazebo Simulator..."
(cd ~/shell_urban_simulator/docker && docker compose up) &
SIM_PID=$!

# Give Gazebo 15 seconds to load before starting SLAM
echo "[INFO] Waiting 15 seconds for Gazebo to initialize..."
sleep 15

# 5. Start the SLAM Stack (using --no-sim because Gazebo is already running)
echo "[INFO] Starting SLAM Stack..."
SIM_DIR=~/shell_urban_simulator DOCKER_IMAGE="${DOCKER_IMAGE}" ./scripts/run_slam_sim_jazzy.sh --with-wheel-sim --with-backend --install-rviz --no-sim &
MAIN_PID=$!

# 6. Wait for the SLAM container to start running
echo "Waiting for SLAM Docker container to initialize..."
while ! docker ps | grep -q "slam_jazzy_sim"; do
    sleep 2
done

# 7. Wait for the nodes to start publishing
echo "Waiting 15 seconds for nodes to boot..."
sleep 15

# 8. Open the Teleop window
echo "Opening Teleop window..."
CONTAINER_ID=$(docker ps -q --filter "name=slam_jazzy_sim" | head -n 1)

if [ -n "$CONTAINER_ID" ]; then
    if command -v gnome-terminal &> /dev/null; then
        gnome-terminal -- bash -c "docker exec -it $CONTAINER_ID bash -c 'source /opt/ros/${ROS_DISTRO}/setup.bash && ros2 run teleop_twist_keyboard teleop_twist_keyboard'; exec bash"
    elif command -v xterm &> /dev/null; then
        xterm -e "docker exec -it $CONTAINER_ID bash -c 'source /opt/ros/${ROS_DISTRO}/setup.bash && ros2 run teleop_twist_keyboard teleop_twist_keyboard'"
    fi
else
    echo "[WARN] SLAM container not found. Please open a terminal manually and run teleop."
fi

# 9. Cleanup handler so Ctrl+C kills both Gazebo and SLAM
cleanup() {
    echo ""
    echo "[INFO] Shutting down Gazebo and SLAM..."
    kill -INT $MAIN_PID 2>/dev/null || true
    kill -INT $SIM_PID 2>/dev/null || true
    wait
}
trap cleanup INT TERM

# Keep script running
wait $MAIN_PID