"""Tests for scan_matching using a synthetic room with a known motion."""
import numpy as np

from lidar_odometry import scan_matching as sm


def make_room(seed=0, n=4000):
    """Random points on an L-shaped set of walls, floor and a box."""
    rng = np.random.default_rng(seed)
    floor = np.c_[rng.uniform(-8, 8, n), rng.uniform(-8, 8, n), np.zeros(n)]
    wall_x = np.c_[np.full(n, 8.0), rng.uniform(-8, 8, n), rng.uniform(0, 3, n)]
    wall_y = np.c_[rng.uniform(-8, 8, n), np.full(n, 8.0), rng.uniform(0, 3, n)]
    box = np.c_[rng.uniform(1, 3, n), rng.uniform(-3, -1, n), rng.uniform(0, 2, n)]
    return np.vstack([floor, wall_x, wall_y, box])


def pose(x, y, yaw):
    c, s = np.cos(yaw), np.sin(yaw)
    T = np.eye(4)
    T[:2, :2] = [[c, -s], [s, c]]
    T[:2, 3] = [x, y]
    return T


def apply(T, pts):
    return pts @ T[:3, :3].T + T[:3, 3]


def test_register_recovers_known_motion():
    prev_pts = make_room()
    T_true = pose(0.4, 0.1, np.deg2rad(2.0))
    curr_pts = apply(np.linalg.inv(T_true), prev_pts)  # same scene seen after moving

    prev = sm.preprocess(prev_pts, voxel_size=0.2)
    curr = sm.preprocess(curr_pts, voxel_size=0.2)
    T_est, fitness, _ = sm.register(curr, prev, max_corr_dist=1.0)

    assert fitness > 0.9
    assert np.linalg.norm(T_est[:3, 3] - T_true[:3, 3]) < 0.05  # 5 cm
    assert np.allclose(T_est[:3, :3], T_true[:3, :3], atol=0.01)


def test_register_same_scan_gives_identity():
    pts = make_room()
    cloud = sm.preprocess(pts, voxel_size=0.2)
    T_est, _, _ = sm.register(cloud, cloud)
    assert np.allclose(T_est, np.eye(4), atol=1e-6)


def test_preprocess_removes_nan_and_out_of_range():
    pts = np.array([[1.0, 0, 0], [np.nan, 0, 0], [0.1, 0, 0], [100.0, 0, 0]])
    cloud = sm.preprocess(pts, min_range=0.5, max_range=60.0, voxel_size=0.01)
    assert len(cloud.points) == 1


def test_accumulate_chains_motions():
    step = pose(1.0, 0.0, 0.0)
    T = np.eye(4)
    for _ in range(3):
        T = sm.accumulate(T, step)
    assert np.allclose(T[:3, 3], [3.0, 0.0, 0.0])
