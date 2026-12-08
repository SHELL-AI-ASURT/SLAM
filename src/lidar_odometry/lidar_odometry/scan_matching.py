"""Scan matching core (no ROS dependency).

Given two LiDAR scans, estimate how the sensor moved between them.
Convention: ``T_prev_curr`` is the pose of the current scan frame expressed
in the previous scan frame (a 4x4 homogeneous matrix, meters / radians).
"""
import numpy as np
import open3d as o3d


def preprocess(points, min_range=0.5, max_range=60.0, voxel_size=0.3):
    """Clean an (N, 3) array of points and return a downsampled cloud.

    Removes NaN/Inf points, drops points closer than ``min_range`` (the
    vehicle itself) or farther than ``max_range`` (noisy), then keeps one
    point per voxel to make ICP faster.
    """
    pts = np.asarray(points, dtype=np.float64)
    pts = pts[np.isfinite(pts).all(axis=1)]
    dist = np.linalg.norm(pts, axis=1)
    pts = pts[(dist > min_range) & (dist < max_range)]
    cloud = o3d.geometry.PointCloud()
    cloud.points = o3d.utility.Vector3dVector(pts)
    return cloud.voxel_down_sample(voxel_size)


def register(curr, prev, max_corr_dist=1.0, init=None):
    """Estimate T_prev_curr with point-to-point ICP.

    Args:
        curr: current scan (open3d PointCloud), the ICP "source".
        prev: previous scan (open3d PointCloud), the ICP "target".
        max_corr_dist: max distance (m) to pair two points.
        init: initial guess for T_prev_curr (4x4), identity if None.

    Returns:
        (T_prev_curr, fitness, rmse). ``fitness`` is the fraction of points
        that found a partner (close to 1 is good).
    """
    if init is None:
        init = np.eye(4)
    result = o3d.pipelines.registration.registration_icp(
        curr, prev, max_corr_dist, init,
        o3d.pipelines.registration.TransformationEstimationPointToPoint())
    return result.transformation, result.fitness, result.inlier_rmse


def accumulate(T_odom_prev, T_prev_curr):
    """Chain the new motion onto the running pose: T_odom_curr."""
    return T_odom_prev @ T_prev_curr
