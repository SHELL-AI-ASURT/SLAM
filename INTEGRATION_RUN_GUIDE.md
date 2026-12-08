# SLAM: Full Integration

A fully integrated SLAM system built on ROS 2 and run inside Docker, so that nothing needs to be installed on the host machine apart from Docker and Git.

The system combines:

- **Sensor Fusion** (C++): EKF-based state estimation
- **Wheel Odometry** (Python)
- **Stereo Frontend**
- **SLAM Backend** (GTSAM)
- **Custom ROS 2 interfaces**

---

## Table of Contents

1. [Prerequisites](#prerequisites)
2. [Setup (once only)](#setup-once-only)
3. [Running the System](#running-the-system)
4. [Verifying the System](#verifying-the-system)
5. [Shutting Down](#shutting-down)
6. [Known Issues](#known-issues)
7. [Troubleshooting](#troubleshooting)

---

## Prerequisites

| Requirement | Notes |
|---|---|
| Ubuntu 22.04 or 24.04 | 22.04 uses ROS 2 Humble; 24.04 uses ROS 2 Jazzy |
| Docker | Installed on the host machine |
| Git | Installed on the host machine |

Install Docker and Git on the host:

```bash
sudo apt update
sudo apt install -y docker.io git

# Allow your user to run Docker without sudo
sudo usermod -aG docker $USER
```

> **Important:** after running `usermod`, log out and log back in so that the group change takes effect.

---

## Setup (once only)

### 1. Clone the repository

```bash
git clone https://github.com/SHELL-AI-ASURT/SLAM.git
cd SLAM
git checkout feat/slam-integration
```

### 2. Build the Docker image

Choose the Dockerfile that matches your operating system. The Dockerfiles are used as they are; no edits are needed.

| Host OS | ROS 2 distribution | Build command |
|---|---|---|
| Ubuntu 22.04 | Humble | `docker build -f docker/Dockerfile.humble -t slam-humble .` |
| Ubuntu 24.04 | Jazzy | `docker build -f docker/Dockerfile.jazzy -t slam-jazzy .` |

The first build takes a few minutes. It only needs to be done once.

---

## Running the System

> **Why is there an extra install step?** The Docker image is deliberately lightweight, so some Python and ROS dependencies are **not** baked into it. Because the container is started with `--rm`, it is deleted on exit, and these dependencies must be installed again **every time you start a new container**. It takes roughly 15 seconds.

### 1. Start the container

Run this from the host, inside the `SLAM` folder. The current folder is mounted at `/workspace`.

```bash
# Jazzy (Ubuntu 24.04)
docker run -it --rm --net=host -v $(pwd):/workspace slam-jazzy

# Humble (Ubuntu 22.04)
docker run -it --rm --net=host -v $(pwd):/workspace slam-humble
```

### 2. Install the missing dependencies (inside the container)

This installs OpenCV, GTSAM, RTAB-Map messages and a compatible NumPy version.

**Jazzy (Ubuntu 24.04):**

```bash
apt-get update && apt-get install -y python3-pip python3-opencv ros-jazzy-rtabmap-msgs
pip install gtsam "numpy<2" --break-system-packages --ignore-installed
```

**Humble (Ubuntu 22.04):**

```bash
apt-get update && apt-get install -y python3-pip python3-opencv ros-humble-rtabmap-msgs
pip install gtsam "numpy<2" --break-system-packages --ignore-installed
```

> The `--ignore-installed` flag bypasses a conflict with Ubuntu's system Python packages (the `pluggy` error). `numpy<2` is required for compatibility with OpenCV.

### 3. Build the workspace

This builds all six packages:

```bash
cd /workspace
colcon build --symlink-install
source install/setup.bash
```

### 4. Launch the system

A single command starts all five nodes:

```bash
ros2 launch src/full_slam.launch.py
```

You should see the nodes start up, with the EKF status printing `init=no` every 5 seconds.

---

## Verifying the System

Open a **second terminal** on the host (leave the first one running) and enter the running container:

```bash
docker exec -it $(docker ps -q) bash
```

Then source the workspace and inspect the topics:

```bash
cd /workspace
source install/setup.bash

# List all active topics
ros2 topic list

# Stream the wheel odometry data
ros2 topic echo /wheel/odom
```

If topics are listed and `/wheel/odom` is streaming, the nodes are communicating correctly.

---

## Shutting Down

1. In the **second terminal**, press `Ctrl + C` to stop echoing, then type `exit`.
2. In the **first terminal**, press `Ctrl + C` to stop the launch file.

The container deletes itself automatically (because of `--rm`), so the dependencies must be reinstalled next time.

---

## Known Issues

### Red Python tracebacks on shutdown

Pressing `Ctrl + C` will usually print errors such as `KeyboardInterrupt` or `RCLError: failed to shutdown: rcl_shutdown already called`.

These come from the shutdown sequence of the custom Python nodes, which do not exit gracefully. They are **harmless** and do not indicate a failed integration; the system is stable while running.

---

## Troubleshooting

| Symptom | Likely cause | Fix |
|---|---|---|
| `permission denied` when running `docker` | Group change not yet applied | Log out and back in after `usermod` |
| `ModuleNotFoundError: gtsam`, `cv2` or `numpy` errors | Dependency step skipped in a fresh container | Re-run the install block in [Running the System, step 2](#2-install-the-missing-dependencies-inside-the-container) |
| `Package 'rtabmap_msgs' not found` during `colcon build` | `rtabmap-msgs` not installed in this container | Re-run the install block, then rebuild |
| `docker exec` attaches to the wrong container | More than one container is running | Use `docker ps` to find the correct ID and pass it explicitly |