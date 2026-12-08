"""2D log-odds occupancy grid with Bresenham raycasting."""

import numpy as np
from dataclasses import dataclass



@dataclass
class OccupancyGridConfig:
    width: int = 2000
    height: int = 2000
    resolution: float = 0.10  # meters per cell
    origin_x: float = -100.0   # meters
    origin_y: float = -100.0   # meters
    p_occ: float = 0.70       # probability of occupancy for a hit (~+0.85 log-odds)
    p_free: float = 0.40      # probability of occupancy for a miss (~-0.41 log-odds)
    log_ods_max: float = 4.0       # maximum log-odds value
    logs_ods_min: float = -4.0      # minimum log-odds value


class OccupancyGrid:
    def __init__(self, cfg: OccupancyGridConfig):
        self.cfg = cfg
        self.log_odds = np.zeros((cfg.height, cfg.width), dtype=np.float32)  # log-odds grid initialized to 0 (unknown)
        self.visited = np.zeros((cfg.height, cfg.width), dtype=bool)  # track visited cells
        self.l_occ = float(log_odds(cfg.p_occ))
        self.l_free = float(log_odds(cfg.p_free))


    def in_bounds(self, gx: int, gy: int) -> bool:
        """Check if grid indices are within bounds."""
        return 0 <= gx < self.cfg.width and 0 <= gy < self.cfg.height


    def reset(self):
        """Reset the occupancy grid to unknown state."""
        self.log_odds.fill(0)
        self.visited.fill(False)

    
    # max_range is the lidar's maximum range, discards hits beyond this range
    def integrate_scan(self, pose_x: float, pose_y: float , pose_theta: float, angles: np.ndarray, ranges: np.ndarray, max_range:float = 30.0, free_range:float = 15.0):
        rx, ry = self.world_to_grid(pose_x, pose_y)
        if not self.in_bounds(rx, ry):
            return  # Vehicle pose is out of bounds, skip integration
        
        is_hit = np.isfinite(ranges) & (ranges > 0.0) & (ranges < max_range)

        clear_dist = min(free_range, max_range)
        ray_ranges = np.minimum(np.where(np.isinf(ranges), clear_dist, ranges), max_range)
        valid = np.isfinite(ray_ranges) & (ray_ranges > 0.0)
        valid_hits = is_hit[valid]
        valid_angles = angles[valid]
        valid_ranges = ray_ranges[valid]

        if valid_ranges.size == 0:
            return  # No valid ranges to integrate

        world_angles = pose_theta + valid_angles
        hit_xs = pose_x + valid_ranges * np.cos(world_angles)
        hit_ys = pose_y + valid_ranges * np.sin(world_angles)

        # Deduplicate per scan: each cell updates at most once, and wall hits win over free rays
        free_cells: set[tuple[int, int]] = set()
        occ_cells: set[tuple[int, int]] = set()

        for is_obstacle, hx_w, hy_w in zip(valid_hits, hit_xs, hit_ys):
            hx, hy = self.world_to_grid(float(hx_w), float(hy_w))
            cells = bresenham(rx, ry, hx, hy)
            if not cells:
                continue

            for cx, cy in cells[:-1]:
                if not self.in_bounds(cx, cy):
                    break
                free_cells.add((cx, cy))

            ex, ey = cells[-1]
            if self.in_bounds(ex, ey):
                if is_obstacle:
                    occ_cells.add((ex, ey))
                else:
                    free_cells.add((ex, ey))

        free_cells -= occ_cells
        for cx, cy in free_cells:
            self.update_cell(cx, cy, self.l_free)
        for ex, ey in occ_cells:
            self.update_cell(ex, ey, self.l_occ)



    def world_to_grid(self, x: float, y: float) -> tuple[int, int]:
        """Convert world coordinates to grid indices."""
        gx = int(np.floor((x - self.cfg.origin_x) / self.cfg.resolution))
        gy = int(np.floor((y - self.cfg.origin_y) / self.cfg.resolution))
        return gx, gy

    def update_cell(self, gx: int, gy: int, log_odds_update: float):
        """Update the log-odds value of a cell."""
        if self.in_bounds(gx, gy):
            val = float(self.log_odds[gy, gx]) + log_odds_update
            self.log_odds[gy, gx] = min(self.cfg.log_ods_max, max(self.cfg.logs_ods_min, val))
            self.visited[gy, gx] = True

    def get_probability_grid(self) -> np.ndarray:
        """Convert the log-odds grid to a probability grid."""
        return log_odds_to_probability(self.log_odds)

    def to_ros_data(self) -> np.ndarray:
        """Export flattened row-major int8 array for nav_msgs/OccupancyGrid.data.

        Unvisited cells are -1; visited cells are probabilities scaled to [0, 100].
        """
        probs = self.get_probability_grid()
        ros_grid = np.rint(probs * 100.0).astype(np.int8)
        ros_grid[~self.visited] = -1
        return ros_grid.ravel()


def bresenham(x0: int, y0: int, x1: int, y1: int) -> list[tuple[int, int]]:
    cells = []
    dx = abs(x1 - x0)
    dy = abs(y1 - y0)
    sx = 1 if x0 < x1 else -1   # direction to step in x (+1 or -1)
    sy = 1 if y0 < y1 else -1   # direction to step in y (+1 or -1)
    err = dx - dy

    x, y = x0, y0
    while True:
        cells.append((x, y))
        if x == x1 and y == y1:
            break
        e2 = 2 * err
        if e2 > -dy:            # step in x
            err -= dy
            x += sx
        if e2 < dx:             # step in y
            err += dx
            y += sy
    return cells







def log_odds(p: np.ndarray) -> np.ndarray:
    """Convert probabilities to log-odds values."""
    return np.log(p / (1 - p))

def log_odds_to_probability(log_odds: np.ndarray) -> np.ndarray:
    """Convert log-odds values to probabilities."""
    return 1 - 1 / (1 + np.exp(log_odds))


