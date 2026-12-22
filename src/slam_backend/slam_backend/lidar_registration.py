import numpy as np
import open3d as o3d


def preprocess(
    points,
    min_range=0.5,
    max_range=60.0,
    voxel_size=0.3
):

    pts = np.asarray(points, dtype=np.float64)

    pts = pts[np.isfinite(pts).all(axis=1)]

    dist = np.linalg.norm(pts, axis=1)

    pts = pts[
        (dist > min_range) &
        (dist < max_range)
    ]

    cloud = o3d.geometry.PointCloud()

    cloud.points = o3d.utility.Vector3dVector(pts)

    return cloud.voxel_down_sample(voxel_size)


def register(
    curr,
    prev,
    max_corr_dist=1.0,
    init=None
):

    if init is None:
        init = np.eye(4)

    result = o3d.pipelines.registration.registration_icp(
        curr,
        prev,
        max_corr_dist,
        init,
        o3d.pipelines.registration.
        TransformationEstimationPointToPoint()
    )

    return (
        result.transformation,
        result.fitness,
        result.inlier_rmse
    )
