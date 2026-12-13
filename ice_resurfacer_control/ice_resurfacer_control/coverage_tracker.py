"""Pure-Python ice resurfacing coverage grid with oriented rectangular conditioner footprint."""

import math
import numpy as np

from .path_planner import DEFAULT_RINK, RinkGeometry


class IceCoverageTracker:
    """Maintains a 2D occupancy grid of cleaned vs uncleaned rink ice."""

    def __init__(
        self,
        rink: RinkGeometry = DEFAULT_RINK,
        resolution: float = 0.1,
        grid_width: float = 60.0,
        grid_height: float = 30.0,
    ):
        self.rink = rink
        self.resolution = float(resolution)
        self.grid_width = float(grid_width)
        self.grid_height = float(grid_height)
        self.width_cells = int(self.grid_width / self.resolution)
        self.height_cells = int(self.grid_height / self.resolution)
        self.origin_x = -self.grid_width / 2.0
        self.origin_y = -self.grid_height / 2.0

        self.rink_mask = self._build_rink_mask()
        self.total_ice_cells = int(np.count_nonzero(self.rink_mask))
        self.grid = np.full((self.height_cells, self.width_cells), -1, dtype=np.int8)
        self.reset()

    def _build_rink_mask(self) -> np.ndarray:
        xs = self.origin_x + np.arange(self.width_cells, dtype=np.float64) * self.resolution
        ys = self.origin_y + np.arange(self.height_cells, dtype=np.float64) * self.resolution
        abs_x = np.abs(xs)[np.newaxis, :]
        abs_y = np.abs(ys)[:, np.newaxis]

        in_box = (abs_x <= 30.0) & (abs_y <= 15.0)
        in_straight = (abs_x <= (30.0 - self.rink.corner_radius)) | (
            abs_y <= (15.0 - self.rink.corner_radius)
        )
        corner_dist = np.hypot(
            np.maximum(0.0, abs_x - (30.0 - self.rink.corner_radius)),
            np.maximum(0.0, abs_y - (15.0 - self.rink.corner_radius)),
        )
        return in_box & (in_straight | (corner_dist <= self.rink.corner_radius))

    def reset(self):
        """Clear all resurfaced cells back to uncleaned ice (0) while keeping outside (-1)."""
        self.grid.fill(-1)
        self.grid[self.rink_mask] = 0

    def paint_conditioner(self, rx: float, ry: float, ryaw: float):
        """Mark rink cells covered by the oriented rectangular conditioner footprint."""
        cos_y = math.cos(ryaw)
        sin_y = math.sin(ryaw)

        cond_x = rx + self.rink.conditioner_offset_x * cos_y
        cond_y = ry + self.rink.conditioner_offset_x * sin_y

        half_l = self.rink.conditioner_length / 2.0
        half_w = self.rink.conditioner_width / 2.0
        bound_cells = int(math.ceil(math.hypot(half_l, half_w) / self.resolution))

        cx = int(round((cond_x - self.origin_x) / self.resolution))
        cy = int(round((cond_y - self.origin_y) / self.resolution))

        y_min = max(0, cy - bound_cells)
        y_max = min(self.height_cells, cy + bound_cells + 1)
        x_min = max(0, cx - bound_cells)
        x_max = min(self.width_cells, cx + bound_cells + 1)

        if x_min >= x_max or y_min >= y_max:
            return

        xs = self.origin_x + np.arange(x_min, x_max, dtype=np.float64) * self.resolution
        ys = self.origin_y + np.arange(y_min, y_max, dtype=np.float64) * self.resolution
        dx = xs[np.newaxis, :] - cond_x
        dy = ys[:, np.newaxis] - cond_y

        local_x = dx * cos_y + dy * sin_y
        local_y = -dx * sin_y + dy * cos_y

        rect_mask = (
            (np.abs(local_x) <= half_l)
            & (np.abs(local_y) <= half_w)
            & self.rink_mask[y_min:y_max, x_min:x_max]
        )
        self.grid[y_min:y_max, x_min:x_max][rect_mask] = 100

    def completion_percent(self) -> float:
        """Percentage [0, 100] of valid rink cells marked resurfaced."""
        if self.total_ice_cells <= 0:
            return 0.0
        cleaned = int(np.count_nonzero(self.grid == 100))
        return (cleaned / self.total_ice_cells) * 100.0

    def grid_data_list(self):
        """Return flattened int list suitable for nav_msgs/OccupancyGrid.data."""
        return self.grid.flatten().tolist()
