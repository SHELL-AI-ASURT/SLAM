import numpy as np


def generate_scan_context(
    points,
    num_rings=20,
    num_sectors=60,
    max_radius=15.0,
    lidar_height=1.0
):

    descriptor = np.zeros(
        (num_rings, num_sectors),
        dtype=np.float64
    )

    x = points[:, 0]
    y = points[:, 1]
    z = points[:, 2] + lidar_height

    # Convert Cartesian coordinates to polar coordinates
    radius = np.hypot(x, y)

    angle = np.mod(
        np.arctan2(y, x),
        2 * np.pi
    )

    # Keep points within the descriptor radius
    valid = (radius > 0) & (radius < max_radius)

    radius = radius[valid]
    angle = angle[valid]
    z = z[valid]

    # Determine the ring and sector of each point
    ring_indices = np.floor(
        radius / max_radius * num_rings
    ).astype(int)

    sector_indices = np.floor(
        angle / (2 * np.pi) * num_sectors
    ).astype(int)

    ring_indices = np.clip(
        ring_indices, 0, num_rings - 1
    )

    sector_indices = np.clip(
        sector_indices, 0, num_sectors - 1
    )

    # Store the maximum height in each cell
    np.maximum.at(
        descriptor,
        (ring_indices, sector_indices),
        z
    )

    return descriptor

def compare_scan_context(previous, current):

    best_similarity = -1.0
    best_shift = 0

    num_sectors = current.shape[1]

    for shift in range(num_sectors):

        # Rotate the current descriptor
        shifted = np.roll(current, shift, axis=1)

        # Calculate column-wise cosine similarity
        dot_products = np.sum(
            previous * shifted, axis=0
        )

        previous_norms = np.linalg.norm(
            previous, axis=0
        )

        current_norms = np.linalg.norm(
            shifted, axis=0
        )

        denominator = previous_norms * current_norms

        valid = denominator > 1e-8

        if not np.any(valid):
            continue

        similarity = np.mean(
            dot_products[valid] / denominator[valid]
        )

        if similarity > best_similarity:

            best_similarity = similarity
            best_shift = shift

    return best_similarity, best_shift