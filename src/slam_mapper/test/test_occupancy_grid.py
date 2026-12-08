"""Unit tests for occupancy_grid.py."""

import numpy as np

from slam_mapper.occupancy_grid import (
    OccupancyGrid,
    OccupancyGridConfig,
    bresenham,
    log_odds,
    log_odds_to_probability,
)


def test_log_odds_roundtrip():
    probs = np.array([0.1, 0.3, 0.5, 0.7, 0.9], dtype=np.float64)
    recovered = log_odds_to_probability(log_odds(probs))
    assert np.allclose(recovered, probs, atol=1e-6)


def test_bresenham_line_endpoints_and_continuity():
    cells = bresenham(0, 0, 5, 3)
    assert cells[0] == (0, 0)
    assert cells[-1] == (5, 3)
    # Consecutive cells must be 8-connected
    for (x0, y0), (x1, y1) in zip(cells, cells[1:]):
        assert abs(x1 - x0) <= 1 and abs(y1 - y0) <= 1


def test_integrate_scan_marks_free_occupied_and_unknown():
    cfg = OccupancyGridConfig(width=40, height=40, resolution=0.5, origin_x=-10.0, origin_y=-10.0)
    grid = OccupancyGrid(cfg)

    angles = np.array([0.0], dtype=np.float32)
    ranges = np.array([5.0], dtype=np.float32)
    grid.integrate_scan(0.0, 0.0, 0.0, angles, ranges, max_range=20.0)

    mx, my = grid.world_to_grid(2.5, 0.0)
    hx, hy = grid.world_to_grid(5.0, 0.0)
    ros = grid.to_ros_data().reshape((cfg.height, cfg.width))

    assert 0 <= ros[my, mx] < 50   # Free
    assert ros[hy, hx] > 50        # Occupied
    assert ros[0, 0] == -1         # Unknown


def test_rotated_robot_pose_transforms_hit_correctly():
    cfg = OccupancyGridConfig(width=40, height=40, resolution=0.5, origin_x=-10.0, origin_y=-10.0)
    grid = OccupancyGrid(cfg)

    # Robot at cell center (0.25, 0.25) facing +Y (yaw = +pi/2), obstacle 4 m ahead -> (0.25, 4.25)
    grid.integrate_scan(
        pose_x=0.25,
        pose_y=0.25,
        pose_theta=np.pi / 2.0,
        angles=np.array([0.0], dtype=np.float32),
        ranges=np.array([4.0], dtype=np.float32),
        max_range=20.0,
    )

    hx, hy = grid.world_to_grid(0.25, 4.25)
    assert grid.log_odds[hy, hx] > 0.0


def test_max_range_does_not_create_phantom_wall():
    cfg = OccupancyGridConfig(width=40, height=40, resolution=0.5, origin_x=-10.0, origin_y=-10.0)
    grid = OccupancyGrid(cfg)

    grid.integrate_scan(
        0.0, 0.0, 0.0,
        angles=np.array([0.0], dtype=np.float32),
        ranges=np.array([5.0], dtype=np.float32),
        max_range=5.0,
    )

    mx, my = grid.world_to_grid(2.5, 0.0)
    hx, hy = grid.world_to_grid(5.0, 0.0)
    assert grid.log_odds[my, mx] < 0.0
    assert grid.log_odds[hy, hx] < 0.0  # Free, not occupied (no phantom wall)


def test_inf_ray_clears_only_up_to_free_range():
    cfg = OccupancyGridConfig(width=80, height=40, resolution=0.5, origin_x=-5.0, origin_y=-10.0)
    grid = OccupancyGrid(cfg)

    grid.integrate_scan(
        0.0, 0.0, 0.0,
        angles=np.array([0.0], dtype=np.float32),
        ranges=np.array([np.inf], dtype=np.float32),
        max_range=30.0,
        free_range=15.0,
    )

    near_x, near_y = grid.world_to_grid(10.0, 0.0)
    edge_x, edge_y = grid.world_to_grid(15.0, 0.0)
    far_x, far_y = grid.world_to_grid(20.0, 0.0)

    assert grid.log_odds[near_y, near_x] < 0.0   # Free inside free_range
    assert grid.log_odds[edge_y, edge_x] < 0.0   # Free at edge (no phantom wall)
    assert not grid.visited[far_y, far_x]        # Still unknown beyond free_range


def test_dynamic_obstacle_clears_after_moving_away():
    cfg = OccupancyGridConfig(
        width=40, height=40, resolution=0.5, origin_x=-10.0, origin_y=-10.0,
        p_occ=0.9, p_free=0.3, log_ods_max=4.0, logs_ods_min=-4.0,
    )
    grid = OccupancyGrid(cfg)

    for _ in range(10):
        grid.integrate_scan(0.0, 0.0, 0.0, np.array([0.0]), np.array([3.0]), max_range=20.0)

    ox, oy = grid.world_to_grid(3.0, 0.0)
    assert np.isclose(grid.log_odds[oy, ox], cfg.log_ods_max)

    # Obstacle moves away; rays now pass through (3.0, 0.0) to hit wall at 8.0 m
    for _ in range(10):
        grid.integrate_scan(0.0, 0.0, 0.0, np.array([0.0]), np.array([8.0]), max_range=20.0)

    assert grid.log_odds[oy, ox] < 0.0
