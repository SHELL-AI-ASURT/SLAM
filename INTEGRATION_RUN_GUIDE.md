# SLAM: Full Integration

A fully integrated SLAM system built on ROS 2 and run entirely inside Docker, so that no manual dependency installation is needed on the host machine.

The system combines:

- **Sensor Fusion** (C++): EKF-based state estimation
- **Wheel Odometry** (Python)
- **Stereo Frontend**
- **SLAM Backend** (GTSAM)
- **Custom ROS 2 interfaces**

---

## Table of Contents

1. [Prerequisites](#prerequisites)
2. [Quick Start](#quick-start)
3. [Detailed Setup](#detailed-setup)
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

## Quick Start

Replace `humble` with `jazzy` throughout if you are on Ubuntu 24.04.

```bash
# 1. Clone and switch to the integration branch
git clone <https://github.com/SHELL-AI-ASURT/SLAM.git> SLAM
cd SLAM
git checkout feat/slam-integration

# 2. Build the Docker image (first time only)
docker build -f docker/Dockerfile.humble -t slam-humble .

# 3. Start the container
docker run -it --rm --net=host -v $(pwd):/workspace slam-humble

# 4. Inside the container: build and launch
cd /workspace
colcon build --symlink-install
source install/setup.bash
ros2 launch src/full_slam.launch.py
```

---

## Detailed Setup

### 1. Clone the repository

```bash
git clone <https://github.com/SHELL-AI-ASURT/SLAM.git> SLAM
cd SLAM
git checkout feat/full-slam-integration
```

### 2. Check the Dockerfile dependencies

To avoid missing-dependency errors (for example `gtsam` or `numpy`), confirm that the following lines appear at the very bottom of **both** `docker/Dockerfile.humble` and `docker/Dockerfile.jazzy`:

```dockerfile
# Install Python dependencies for SLAM
RUN apt-get update && apt-get install -y python3-pip
RUN pip install gtsam "numpy<2" --break-system-packages
```

### 3. Build the Docker image

Choose the Dockerfile that matches your operating system.

| Host OS | ROS 2 distribution | Build command |
|---|---|---|
| Ubuntu 22.04 | Humble | `docker build -f docker/Dockerfile.humble -t slam-humble .` |
| Ubuntu 24.04 | Jazzy | `docker build -f docker/Dockerfile.jazzy -t slam-jazzy .` |

> The first build takes several minutes because it downloads the ROS 2 base image and installs heavy dependencies such as GTSAM and OpenCV. It only needs to be done once.

### 4. Start the container

The current folder is mounted at `/workspace` inside the container.

```bash
# Humble
docker run -it --rm --net=host -v $(pwd):/workspace slam-humble

# Jazzy
docker run -it --rm --net=host -v $(pwd):/workspace slam-jazzy
```

Your prompt will change to `root@...`, indicating that you are now inside the container.

### 5. Build the workspace (inside Docker)

This builds all six packages:

```bash
cd /workspace
colcon build --symlink-install
source install/setup.bash
```

### 6. Launch the system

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

Because the container was started with `--rm`, it deletes itself automatically and frees its resources.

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
| `ModuleNotFoundError: gtsam` or `numpy` errors | Dockerfile lines missing | Add the lines from [step 2](#2-check-the-dockerfile-dependencies) and rebuild the image |
| `docker exec` attaches to the wrong container | More than one container is running | Use `docker ps` to find the correct ID and pass it explicitly |