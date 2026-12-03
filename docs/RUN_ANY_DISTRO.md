# Running on ROS 2 Humble or Jazzy

Run all commands from the repository root.

## A. Docker (recommended)

| Distro | Service |
|---|---|
| Jazzy | `jazzy` |
| Humble | `humble` |

```bash
# Replace jazzy with humble as required
docker compose build jazzy
docker compose run --rm jazzy bash -c "colcon test --parallel-workers 1 --event-handlers console_direct+; colcon test-result --verbose"

# Terminal 1: start a container and the encoder
docker compose run --rm --name slam_jazzy jazzy ros2 run encoder_interface encoder_node
# Terminal 2: odometry in the same container
docker exec -it slam_jazzy /ws/entrypoint.sh ros2 run wheel_odometry wheel_odometry_node
# Terminal 3: check the output
docker exec -it slam_jazzy /ws/entrypoint.sh ros2 topic hz /wheel/odom
```

Rebuild the image after changing source code. Communication between Humble and Jazzy containers is not tested or supported.

## B. Native installation

| Distro | Ubuntu | First command in every terminal |
|---|---|---|
| Jazzy | 24.04 | `source /opt/ros/jazzy/setup.bash` |
| Humble | 22.04 | `source /opt/ros/humble/setup.bash` |

Build (use a clean terminal when changing distro):

```bash
source /opt/ros/jazzy/setup.bash   # or humble
rm -rf build install log
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
source install/setup.bash
```

Run, in separate terminals (source both setup files in each):

```bash
ros2 run encoder_interface encoder_node          # terminal 1
ros2 run wheel_odometry wheel_odometry_node      # terminal 2
ros2 topic hz /wheel/odom                        # terminal 3, about 50 Hz
ros2 topic echo --once /wheel/odom
```

Launch files can be used instead of `ros2 run`:

```bash
ros2 launch encoder_interface encoder.launch.py
ros2 launch wheel_odometry wheel_odometry.launch.py
```

Tests (stop running nodes first; both packages share topic names):

```bash
colcon test --packages-select encoder_interface wheel_odometry --parallel-workers 1 --event-handlers console_direct+
colcon test-result --verbose
```

Expected: 0 errors and 0 failures.
