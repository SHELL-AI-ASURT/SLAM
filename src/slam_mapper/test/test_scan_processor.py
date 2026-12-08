"""Unit tests for scan_processor.py."""

import numpy as np

from slam_mapper.scan_processor import ScanConfig, pointcloud_to_2d_scan


def test_empty_pointcloud_returns_all_inf():
    cfg = ScanConfig(num_bins=360)
    angles, ranges = pointcloud_to_2d_scan(np.empty((0, 3), dtype=np.float32), cfg)
    assert angles.shape == (360,)
    assert ranges.shape == (360,)
    assert np.all(np.isinf(ranges))


def test_filters_ground_ceiling_self_hits_and_nans():
    cfg = ScanConfig(z_min=0.25, z_max=1.85, min_range=0.8, max_range=30.0, num_bins=360)
    points = np.array(
        [
            [5.0, 0.0, 0.10],     # Ground -> filtered
            [5.0, 0.0, 2.50],     # Ceiling -> filtered
            [0.4, 0.0, 1.00],     # Vehicle self-hit -> filtered
            [35.0, 0.0, 1.00],    # Beyond max_range -> filtered
            [np.nan, 0.0, 1.00],  # NaN -> filtered
            [6.0, 0.0, 0.90],     # Valid obstacle at 6 m
            [4.0, 0.0, 1.00],     # Closer valid obstacle in same bin -> wins
        ],
        dtype=np.float32,
    )

    angles, ranges = pointcloud_to_2d_scan(points, cfg)
    valid = np.where(np.isfinite(ranges))[0]
    assert valid.size == 1
    assert np.isclose(ranges[valid[0]], 4.0, atol=1e-4)
    assert np.isclose(angles[valid[0]], 0.0, atol=1e-2)


def test_sensor_offset_shifts_into_base_link():
    cfg = ScanConfig(z_min=0.5, z_max=1.5, min_range=0.5, max_range=20.0, num_bins=360)
    # In velodyne_link z=0.0; adding offset (-0.2, 0.0, 0.92) puts it at (4.8, 0.0, 0.92)
    points = np.array([[5.0, 0.0, 0.0]], dtype=np.float32)
    _, ranges = pointcloud_to_2d_scan(points, cfg, sensor_offset=(-0.2, 0.0, 0.92))

    valid = ranges[np.isfinite(ranges)]
    assert valid.size == 1
    assert np.isclose(valid[0], 4.8, atol=1e-4)
