# SLAM: Full Integration

A fully integrated SLAM stack for the Shell Eco-marathon autonomous vehicle, running on ROS 2 inside Docker. A Gazebo simulator (`shell_urban_simulator`) provides live sensor data.

All dependencies required by the SLAM nodes are baked into the Docker images. No manual dependency installation is needed on the host or inside the container.


## Contents

1. [Packages](#packages)
2. [Data flow](#data-flow)
3. [Prerequisites](#prerequisites)
4. [Setup (once per machine)](#setup-once-per-machine)
5. [Running the system](#running-the-system)
6. [Verifying the system](#verifying-the-system)
7. [Shutting down](#shutting-down)
8. [Known issues](#known-issues)
9. [Troubleshooting](#troubleshooting)
10. [Maintainer notes](#maintainer-notes)

---

## Packages

The workspace contains **8 packages**:

| Package | Purpose |
|---|---|
| `slam_interfaces` | Custom messages (`VisualKeyframe`) |
| `slam_sensor_fusion` | C++ EKF fusing IMU, wheel, LiDAR and visual inputs |
| `lidar_odometry` | Python scan matching (Open3D ICP), publishes `/lidar_odom` |
| `slam_mapper` | Builds `/map` from `/scan/points` and the fused pose |
| `slam_backend` | GTSAM factor graph, publishes `/optimized_path` |
| `stereo_frontend` | ZED image to `VisualKeyframe` |
| `encoder_interface` | Simulated wheel-tick publisher |
| `wheel_odometry` | Wheel ticks to `/wheel/odom` |

When running, the stack starts **7 SLAM nodes plus `rviz2` (8 processes)**. The `stereo_frontend` package runs as `visual_keyframe_node`.

---

## Data flow

Only topics named in this repository's launch flow are shown.

```
Gazebo
  ├─ /scan/points ──┬─► lidar_odometry ──► /lidar_odom ──┐
  │                 └─► slam_mapper ──────────────► /map │
  │                          ▲                           ▼
  ├─ /odom (EKF wheel input) ───────────────► slam_sensor_fusion (EKF)
  │                                                      │
  │                                                      ▼
  │                                        /slam/odometry/filtered ──┬─► slam_mapper
  │                                                                  └─► slam_backend ──► /optimized_path
  │                                                                          ▲
  └─ /camera/rgb/image ──┐                                                   │
     /camera/depth/image ┴─► stereo_frontend ──► /visual_keyframes ───────────┘

encoder_interface ─► wheel_odometry ─► /wheel/odom   (published, but NOT fused by the EKF)
```

Notes on the diagram:

- It is **simplified**: the EKF also subscribes to `/imu` and `/visual_odom`, which are not drawn.
- The mapper is drawn as using the fused pose (`/slam/odometry/filtered`). Confirm this against the running node with `ros2 node info /slam_mapper_node`, because the mapper's odometry topic is set in `src/slam_mapper/config/mapper_params.yaml` and may differ.
- The EKF's **wheel input is Gazebo's `/odom`**, not `/wheel/odom`. The Python `encoder_interface` and `wheel_odometry` nodes run and publish, but their output is not currently consumed by the EKF.
- The EKF is also configured with a `/visual_odom` input. See [Fusion inputs](#fusion-inputs) to check whether anything publishes it.

---

## Prerequisites

| Requirement | Notes |
|---|---|
| Ubuntu 22.04 or 24.04 | 22.04 uses ROS 2 **Humble**; 24.04 uses ROS 2 **Jazzy** |
| Docker and Docker Compose | `docker compose version` must work |
| Git | Installed on the host |
| NVIDIA GPU and driver | Required by Gazebo; `nvidia-smi` must work |
| `xhost` | Part of `x11-xserver-utils` (usually pre-installed) |

One-time installation:

```bash
sudo apt update
sudo apt install -y docker.io docker-compose-v2 git x11-xserver-utils
sudo usermod -aG docker $USER
# Log out and back in for the group change to take effect.
```

> On Ubuntu 22.04 the `docker-compose-v2` package may not be available. If so, install Docker Engine and the Compose plugin from [Docker's official apt repository](https://docs.docker.com/engine/install/ubuntu/).

---

## Setup (once per machine)

### 1. Clone the simulator

It must be located at `~/shell_urban_simulator`:

```bash
cd ~
git clone https://github.com/SHELL-AI-ASURT/shell_urban_simulator.git shell_urban_simulator
```

`run_all.sh` looks there by default. If you clone it elsewhere, set `SIM_DIR=/path/to/shell_urban_simulator` when you run the scripts.

### 2. Clone the SLAM repository

```bash
git clone https://github.com/SHELL-AI-ASURT/SLAM.git ~/Documents/RacingTeam/SLAM
cd ~/Documents/RacingTeam/SLAM
git checkout feat/slam-integration
```

Fresh clones can lose the executable bit on scripts, so set it explicitly:

```bash
chmod +x run_all.sh scripts/run_slam_sim_jazzy.sh
```

### 3. Build the Docker image (optional)

`run_all.sh` builds the correct image automatically. To build it in advance:

```bash
# Ubuntu 24.04 (ROS 2 Jazzy)
docker build -f docker/Dockerfile.jazzy -t slam-jazzy .

# Ubuntu 22.04 (ROS 2 Humble)
docker build -f docker/Dockerfile.humble -t slam-humble .
```

The first build typically takes 5 to 10 minutes, depending on your connection (the `open3d` wheel alone is roughly 400 MB). It installs OpenCV, GTSAM, Open3D, RTAB-Map messages, CycloneDDS and teleop.

### 4. Allow GUI applications from Docker

RViz and Gazebo are graphical, so the container needs access to your X server:

```bash
xhost +local:docker
```

Repeat this after every reboot, or add it to `~/.bashrc`. To revoke access afterwards:

```bash
xhost -local:docker
```

---

## Running the system

### One-click launch

```bash
cd ~/Documents/RacingTeam/SLAM
./run_all.sh
```

`run_all.sh` detects your Ubuntu version, sets `ROS_DISTRO` and `DOCKER_IMAGE`, starts the Gazebo simulator, waits about 15 seconds, starts the SLAM stack, and opens a teleop terminal if possible.

Expected sequence:

1. The Gazebo window appears (red car on a red and white track).
2. The terminal prints `Waiting for simulator topics (/scan/points & /odom)...`
3. `Simulator topics detected!` appears and all nodes launch.
4. RViz opens, showing the LiDAR fan, path and occupancy grid.
5. A teleop window opens (only if `gnome-terminal` or `xterm` is available).

### Driving the car

If no teleop window opened, run this in a new terminal. The SLAM container is named `slam_jazzy_sim_<pid>` on **both** distributions (the name is hardcoded in the script), and `$ROS_DISTRO` is expanded **inside** the container, so the command is identical on Jazzy and Humble:

```bash
docker exec -it "$(docker ps -q --filter 'name=slam_jazzy_sim' | head -n 1)" \
  bash -c 'source /opt/ros/$ROS_DISTRO/setup.bash && ros2 run teleop_twist_keyboard teleop_twist_keyboard'
```

Click the teleop terminal, then press `i` to drive forward and `j` / `l` to steer.

### Two-terminal fallback

Use this if `run_all.sh` misbehaves. The script name contains `jazzy`; confirm it also suits your distribution before using it on Humble.

**Terminal 1: Gazebo**

```bash
xhost +local:docker
cd ~/shell_urban_simulator/docker
docker compose up
```

**Terminal 2: SLAM**

```bash
cd ~/Documents/RacingTeam/SLAM
SIM_DIR=~/shell_urban_simulator \
  ./scripts/run_slam_sim_jazzy.sh --with-wheel-sim --with-backend --install-rviz --no-sim
```

**Terminal 3: teleop** (use the command from [Driving the car](#driving-the-car)).

> `src/full_slam.launch.py` is **legacy**. The supported launch path is `run_all.sh`, which calls `scripts/run_slam_sim_jazzy.sh` and loads `scripts/slam_viz.rviz`.

---

## Verifying the system

Run these checks **inside the SLAM container**, so that your results do not depend on the host's ROS installation:

```bash
docker exec -it "$(docker ps -q --filter 'name=slam_jazzy_sim' | head -n 1)" bash
# Inside the container:
source /opt/ros/$ROS_DISTRO/setup.bash
source /workspace/install/${ROS_DISTRO}/setup.bash
```

**Nodes**

```bash
ros2 node list
```

Expected: `/encoder_interface`, `/wheel_odometry`, `/lidar_odometry`, `/slam_sensor_fusion_node`, `/slam_mapper_node`, `/slam_backend`, `/visual_keyframe_node`, `/rviz`.

You will also see extra entries named `transform_listener_impl_*`. These are internal tf2 listeners created inside RViz, the mapper and the backend. They are not separate processes, so expect roughly 10 to 11 entries in total.

**LiDAR odometry connections**

```bash
ros2 topic info /lidar_odom -v
```

Expected: `Publisher count: 1` (`lidar_odometry`) and `Subscription count: 1` (`slam_sensor_fusion_node`). A publisher count of 2 means the node was launched twice (see [Troubleshooting](#troubleshooting)).

**Custom interface**

```bash
ros2 topic info /visual_keyframes -v
```

Expected: `Publisher count: 1` (`visual_keyframe_node`), `Subscription count: 1` (`slam_backend`), type `slam_interfaces/msg/VisualKeyframe`.

**Live data**

```bash
ros2 topic echo /lidar_odom --field pose.pose.position
ros2 topic echo /slam/odometry/filtered --field pose.pose.position
```

Both outputs should change while you drive.

**Mapper input**

```bash
ros2 node info /slam_mapper_node
```

Check which odometry topic appears under *Subscribers*. The data-flow diagram assumes `/slam/odometry/filtered`; if it shows `/lidar_odom`, update the diagram.

**LiDAR log sanity check** (in the `run_all.sh` terminal):

- Lines such as `ICP fitness=0.9x, RMSE=0.0x, position=(…)` should appear at about 10 Hz.
- `Poor ICP match: fitness=…; scan skipped` means ICP is rejecting frames. Raise `max_corr_dist` or lower `min_fitness` in the `lidar_odometry` launch line inside `scripts/run_slam_sim_jazzy.sh`.

### Fusion inputs

The EKF startup log reports its configured inputs, for example `wheel='/odom'(on)` and `visual='/visual_odom'(on)`. To see what each input is actually connected to:

```bash
ros2 topic info /odom -v           # expected: subscribed by slam_sensor_fusion_node
ros2 topic info /wheel/odom -v     # Subscription count 0 means the wheel_odometry output is unused
ros2 topic info /visual_odom -v    # Publisher count 0 means the visual input is enabled but unfed
```

---

## Shutting down

Press `Ctrl+C` in the `run_all.sh` terminal. The trap stops Gazebo and the SLAM container together.

If containers are left behind, remove **only** the project's containers:

```bash
docker ps -a --filter "name=slam_" --format '{{.ID}}\t{{.Names}}'   # review first
docker rm -f $(docker ps -aq --filter "name=slam_") 2>/dev/null || true
```

For leftover simulator containers, run `docker compose down` from `~/shell_urban_simulator/docker`.

> Avoid `docker rm -f $(docker ps -aq)`. It deletes **every** container on the machine, including unrelated ones. Also, host-side `pkill` cannot stop processes that run inside containers.

---

## Known issues

### Red Python tracebacks on shutdown

`ExternalShutdownException`, `KeyboardInterrupt` and `RCLError: failed to shutdown: rcl_shutdown already called` come from Python nodes reacting to the stop signal. They are harmless; the system is stable while running.

### `not found: ".../install/jazzy/slam_interfaces/.../local_setup.bash"`

Cosmetic. Packages are installed in the flat `install/` tree, and the merged `install/jazzy/` does not contain per-package hooks. Ignore it.

### `sequence size exceeds remaining buffer` (from Gazebo)

The `ros_gz` bridge occasionally drops high-rate messages. This is harmless; the EKF still receives thousands of valid samples.

### `setuptools` 80 or newer breaks `colcon`

`colcon-core` requires `setuptools<80`. This is pinned inside the Docker images, which is another reason to build and run everything in the container rather than on the host.

---

## Troubleshooting

| Symptom | Likely cause | Fix |
|---|---|---|
| `permission denied` when running `docker` | `usermod` change not yet applied | Log out and back in |
| `Permission denied` running `./run_all.sh` | Executable bit lost on clone | `chmod +x run_all.sh scripts/run_slam_sim_jazzy.sh` |
| Gazebo window never appears | NVIDIA driver not loaded | `nvidia-smi` must print a table; then `sudo systemctl restart docker` |
| `nvidia-container-runtime: executable file not found` | NVIDIA Container Toolkit not installed or configured | `sudo apt install -y nvidia-container-toolkit && sudo nvidia-ctk runtime configure --runtime=docker && sudo systemctl restart docker` |
| `failed to initialize NVML: Driver Not Loaded` | NVIDIA driver not loaded | `sudo ubuntu-drivers autoinstall`, reboot, then confirm `nvidia-smi` works |
| RViz or Gazebo fails with a display error | X11 access not granted | Run `xhost +local:docker`; confirm the container receives `-e DISPLAY` and `-v /tmp/.X11-unix` |
| `Publisher count: 0` on `/lidar_odom` | `lidar_odometry` node not launched | Check that `run_slam_sim_jazzy.sh` contains the `ros2 run lidar_odometry lidar_odom_node …` block |
| `Publisher count: 2` on `/lidar_odom` | `lidar_odometry` launched twice | Inside the container run `pkill -f lidar_odom_node`, then relaunch once |
| `ModuleNotFoundError: open3d` | Outdated Docker image | Rebuild: `docker build -f docker/Dockerfile.<distro> -t slam-<distro> .` |
| `ModuleNotFoundError: cv2` or NumPy errors | NumPy 2.x installed | Rebuild the image (`numpy<2` is pinned in the Dockerfile) |
| `PermissionError: …/build/lidar_odometry/…` | Docker ran as root, so the host cannot overwrite symlinks | `sudo chown -R $USER:$USER build install log`, then `rm -rf build/lidar_odometry install/lidar_odometry` and rebuild |
| `Package 'lidar_odometry' not found` | Package never built into `install/<distro>` | `colcon build --symlink-install --packages-select lidar_odometry` (inside the container) |
| Teleop window does not open | No `gnome-terminal` or `xterm` in `PATH` | Run the teleop command manually |
| `docker exec` "requires at least 2 arguments" | No running SLAM container (the name filter returned nothing) | Start the stack, then run `docker ps` and confirm a `slam_jazzy_sim_*` container exists |

---

## Maintainer notes

### Dockerfile parity

The statement "no manual installation needed" is only true if both Dockerfiles contain the same dependencies. Check this before every commit:

| Dependency | `Dockerfile.jazzy` | `Dockerfile.humble` |
|---|---|---|
| `python3-pytest`, `python3-pip`, `python3-opencv` | required | required |
| `rtabmap-msgs` | `ros-jazzy-rtabmap-msgs` | `ros-humble-rtabmap-msgs` |
| `teleop-twist-keyboard` | `ros-jazzy-teleop-twist-keyboard` | `ros-humble-teleop-twist-keyboard` |
| `rmw-cyclonedds-cpp` | `ros-jazzy-rmw-cyclonedds-cpp` | `ros-humble-rmw-cyclonedds-cpp` |
| `pip install gtsam "numpy<2" "setuptools<80" open3d` | required | required |

```bash
grep -nE 'apt-get install|pip install' docker/Dockerfile.humble docker/Dockerfile.jazzy
```

### Container naming

`scripts/run_slam_sim_jazzy.sh` hardcodes `CONTAINER_NAME="slam_jazzy_sim_$$"`, and `run_all.sh` filters on `slam_jazzy_sim`, so the name is "jazzy" on Humble too. If you later rename it to `slam_${ROS_DISTRO}_sim_$$`, update the scripts **and** every `docker ps --filter` command in this README together.

### Pre-commit checklist

```bash
cd ~/Documents/RacingTeam/SLAM
grep -nE 'teleop-twist-keyboard|rmw-cyclonedds-cpp|setuptools<80|open3d' docker/Dockerfile.humble docker/Dockerfile.jazzy
grep -n 'odom_topic' src/slam_mapper/config/mapper_params.yaml
grep -n 'lidar_odometry' scripts/run_slam_sim_jazzy.sh     # expect two hits: build list AND a launch line
grep -n 'CONTAINER_NAME' scripts/run_slam_sim_jazzy.sh
grep -n 'slam_jazzy_sim' run_all.sh
ls -l run_all.sh scripts/run_slam_sim_jazzy.sh
git branch --show-current                                  # must contain the lidar integration
```

With the stack running, also confirm `ros2 node list`, `ros2 node info /slam_mapper_node`, and the `/lidar_odom`, `/wheel/odom` and `/visual_odom` topic info against the [Data flow](#data-flow) section.

### Distribution compatibility

Jazzy and Humble are built from **separate images and separate install trees**. A package that builds on one distribution is not guaranteed to build or behave identically on the other. Test on both before merging, and record any differences in the repository documentation.