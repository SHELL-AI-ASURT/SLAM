"""3D LiDAR PointCloud -> 2D virtual polar scan preprocessor."""
from dataclasses import dataclass
import numpy as np


@dataclass
class ScanConfig:
    z_min: float = 0.25
    z_max: float = 1.85
    min_range: float = 0.8
    max_range: float = 30.0
    num_bins: int = 360


def pointcloud_to_2d_scan(points: np.ndarray, cfg: ScanConfig, sensor_offset: tuple[float, float, float] = (0.0, 0.0, 0.0)) -> tuple[np.ndarray, np.ndarray]:
    """Convert a 3D LiDAR point cloud to a 2D virtual polar scan."""

    # Generate bin-center angles for the scan bins
    bin_half_width = np.float32(np.pi / cfg.num_bins)
    angles = np.linspace(-np.pi, np.pi, cfg.num_bins, endpoint=False, dtype=np.float32) + bin_half_width
    # Initialize the scan ranges' distances to infinity
    ranges = np.full(cfg.num_bins, np.inf, dtype=np.float32)

    if points.size == 0:
        return angles, ranges

    dx, dy, dz = sensor_offset

    x = points[:, 0] + dx
    y = points[:, 1] + dy
    z = points[:, 2] + dz

    r = np.hypot(x, y)
    mask = np.isfinite(x) & np.isfinite(y) & np.isfinite(z) & (z >= cfg.z_min) & (z <= cfg.z_max) & (r >= cfg.min_range) & (r <= cfg.max_range)

    x, y, r = x[mask], y[mask], r[mask]
    if r.size == 0:
        return angles, ranges

    theta = np.arctan2(y, x)
    bin_id = np.floor((theta + np.pi) / (2 * np.pi) * cfg.num_bins).astype(int)
    bin_id = np.clip(bin_id, 0, cfg.num_bins - 1)

    np.minimum.at(ranges, bin_id, r)


    return angles, ranges
