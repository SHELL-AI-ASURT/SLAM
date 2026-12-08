# lidar_odometry

LiDAR odometry / scan registration (SLAM node 2).

**Status: work in progress.** The ROS-independent scan-matching core is done and unit-tested on synthetic data. The ROS 2 node (subscriber and publisher), config, launch file and simulator testing are still to do.

## What this node will do

The LiDAR gives a 3D point cloud (a *scan*) about 10 times per second. Comparing each scan with the previous one tells us how far the vehicle moved between them. We publish that motion, accumulated over time, as odometry for the Sensor Fusion node.

```
/scan/points --> preprocess --> ICP vs previous scan --> accumulate pose --> /lidar_odom
(PointCloud2)   (clean+voxel)   (T_prev_curr)            (T_odom_curr)       (Odometry)
```

## Interface

| | Topic | Type | Notes |
|---|---|---|---|
| Input | `/scan/points` | `sensor_msgs/PointCloud2` | ~10 Hz, frame `velodyne_link` |
| Output | `/lidar_odom` | `nav_msgs/Odometry` | `frame_id: odom`, `child_frame_id: velodyne_link` |

- Scan-to-scan matching, so the fusion node should use `pose_differential`.
- This node will not broadcast TF (`odom -> base_link` belongs to the fusion node or the simulator).
- Message timestamps come from the scan header, not the wall clock.
- Covariance is left at zero for now; the fusion node substitutes its fallback values.

## Package contents

| File | Purpose |
|---|---|
| `lidar_odometry/scan_matching.py` | Pure Python/NumPy/Open3D, **no ROS**: `preprocess`, `register`, `accumulate` |
| `test/test_scan_matching.py` | Unit tests on a synthetic room with a known motion |

### Core functions

- `preprocess(points, min_range, max_range, voxel_size)`: drops NaN/Inf points, drops points closer than `min_range` (the vehicle itself) or farther than `max_range` (noise), then voxel-downsamples.
- `register(curr, prev, max_corr_dist, init)`: point-to-point ICP between the current and previous scan. Returns `T_prev_curr` (4x4), fitness and RMSE.
- `accumulate(T_odom_prev, T_prev_curr)`: chains the new motion onto the running pose.

### Convention

`T_prev_curr` is the pose of the current scan frame expressed in the previous scan frame. The running pose is updated as `T_odom_curr = T_odom_prev @ T_prev_curr`. Units are meters and radians.

## Install and test

Requires ROS 2 Humble and Python 3.

```bash
pip3 install open3d numpy pytest
cd src/lidar_odometry
python3 -m pytest test/test_scan_matching.py -q
```

Current tests check that: a known motion (0.4 m, 0.1 m, 2 deg) is recovered within 5 cm; matching a scan with itself returns identity; invalid and out-of-range points are removed; accumulating three 1 m steps gives 3 m.

## Limitations

- Tested on synthetic data only. Not yet validated on the simulator's LiDAR.
- Point-to-point ICP can fail with fast motion or with featureless scenes (long empty corridors, flat open ground).
- Scan-to-scan odometry drifts over time. This is expected and is handled later by fusion and loop closure.
- Python with a dense LiDAR (32 layers x 10,000 samples) may be too slow in real time; `voxel_size` will need tuning.
- Motion distortion within one scan is not corrected.

## Next steps

1. ROS 2 node wrapper: subscribe to `/scan/points`, convert to NumPy, call the core, publish `/lidar_odom`.
2. YAML parameters (topics, frames, `voxel_size`, `max_corr_dist`, ranges) and a launch file with `use_sim_time`.
3. Test on the simulator and compare against ground truth.
4. Tune parameters, then estimate real covariance.
5. Add `docs/architecture` and `docs/theory` pages as required by `rules.md`.
