"""Pure-Python Phase 3B snowpile detection (static-map subtraction + LiDAR docking)."""

from dataclasses import dataclass
import math
from typing import Optional
import numpy as np

from .geometry_utils import dilate_mask


@dataclass
class SnowpileConfig:
    """Geometry, clustering, roughness, and docking limits for the snow pit."""

    pit_x_min: float = -44.00
    pit_x_max: float = -38.50
    pit_y_min: float = -25.50
    pit_y_max: float = -21.00
    wall_subtraction_margin: float = 0.18
    detect_x_min: float = 2.60
    detect_y_abs_max: float = 2.20
    min_cluster_points: int = 8
    min_cluster_width: float = 0.80
    max_cluster_width: float = 4.50
    min_surface_roughness: float = 0.02
    required_confirm_frames: int = 5
    bumper_x_offset: float = 2.55
    target_standoff: float = 0.50
    dock_speed: float = 0.30
    fallback_min_y: float = -25.50
    max_missed_ticks: int = 45


@dataclass
class DockingStepResult:
    """Output of a single Phase 3B LiDAR docking evaluation."""

    action: str  # 'WAIT' | 'CREEP' | 'DOCKED' | 'FALLBACK_Y' | 'NO_NOVEL_POINTS' | 'INVALID_CLUSTERS'
    linear_x: float = 0.0
    angular_z: float = 0.0
    front_x: Optional[float] = None
    center_y: Optional[float] = None
    clearance: Optional[float] = None
    span: Optional[float] = None
    roughness: Optional[float] = None
    cluster_points: int = 0
    newly_locked: bool = False


class SnowpileDetector:
    """Detects a novel snowpile inside the pit ROI via static-map subtraction and steers to dock."""

    def __init__(self, config: SnowpileConfig):
        self.cfg = config
        self.static_wall_mask = None
        self.map_res = None
        self.map_origin_x = None
        self.map_origin_y = None
        self.map_w = 0
        self.map_h = 0

        self.missed_pile_ticks = 0
        self.confirm_count = 0
        self.last_candidate_map_xy = None
        self.logged_pile_lock = False

    def reset(self):
        """Reset temporal confirmation counters before starting a new Phase 3B approach."""
        self.missed_pile_ticks = 0
        self.confirm_count = 0
        self.last_candidate_map_xy = None
        self.logged_pile_lock = False

    def set_static_map(self, grid_2d: np.ndarray, resolution: float, origin_x: float, origin_y: float):
        """Build dilated wall mask from the static map occupancy grid."""
        self.map_res = float(resolution)
        self.map_h, self.map_w = int(grid_2d.shape[0]), int(grid_2d.shape[1])
        self.map_origin_x = float(origin_x)
        self.map_origin_y = float(origin_y)

        occ_mask = grid_2d >= 65
        radius_cells = int(math.ceil(self.cfg.wall_subtraction_margin / self.map_res))
        self.static_wall_mask = dilate_mask(occ_mask, radius_cells)

    def _is_valid_snowpile(self, cluster_pts: np.ndarray):
        if len(cluster_pts) < self.cfg.min_cluster_points:
            return False, 0.0, 0.0

        span = float(np.hypot(np.ptp(cluster_pts[:, 0]), np.ptp(cluster_pts[:, 1])))
        if not (self.cfg.min_cluster_width <= span <= self.cfg.max_cluster_width):
            return False, span, 0.0

        # Mean perpendicular distance from best-fit line (rejects flat pit walls)
        centered = cluster_pts - np.mean(cluster_pts, axis=0)
        _, _, vh = np.linalg.svd(centered, full_matrices=False)
        normal = vh[-1]
        roughness = float(np.mean(np.abs(centered @ normal)))

        if roughness < self.cfg.min_surface_roughness:
            return False, span, roughness

        return True, span, roughness

    def process_scan(
        self,
        ranges: np.ndarray,
        angle_min: float,
        angle_increment: float,
        range_min: float,
        range_max: float,
        rx: float,
        ry: float,
        ryaw: float,
    ) -> DockingStepResult:
        """Evaluate one 2D scan in base_link frame and return the next docking action."""
        if ry <= self.cfg.fallback_min_y:
            return DockingStepResult(action='FALLBACK_Y')

        ranges = np.asarray(ranges, dtype=np.float32)
        angles = angle_min + np.arange(len(ranges), dtype=np.float32) * angle_increment
        valid = np.isfinite(ranges) & (ranges >= range_min) & (ranges <= range_max)
        ranges = ranges[valid]
        angles = angles[valid]

        if ranges.size == 0:
            return DockingStepResult(action='WAIT')

        x_base = ranges * np.cos(angles)
        y_base = ranges * np.sin(angles)

        cos_y = math.cos(ryaw)
        sin_y = math.sin(ryaw)
        x_map = x_base * cos_y - y_base * sin_y + rx
        y_map = x_base * sin_y + y_base * cos_y + ry

        # 1. Filter to snow-pit ROI and ahead of front bumper
        roi_mask = (
            (x_map >= self.cfg.pit_x_min)
            & (x_map <= self.cfg.pit_x_max)
            & (y_map >= self.cfg.pit_y_min)
            & (y_map <= self.cfg.pit_y_max)
            & (x_base >= self.cfg.detect_x_min)
            & (np.abs(y_base) <= self.cfg.detect_y_abs_max)
        )

        xb_roi = x_base[roi_mask]
        yb_roi = y_base[roi_mask]
        xm_roi = x_map[roi_mask]
        ym_roi = y_map[roi_mask]

        # 2. Static-map subtraction: discard points overlapping known static pit walls
        if self.static_wall_mask is not None and xb_roi.size > 0:
            gx = np.floor((xm_roi - self.map_origin_x) / self.map_res).astype(np.int32)
            gy = np.floor((ym_roi - self.map_origin_y) / self.map_res).astype(np.int32)
            in_bounds = (gx >= 0) & (gx < self.map_w) & (gy >= 0) & (gy < self.map_h)
            novel_mask = np.zeros(xb_roi.shape, dtype=bool)
            novel_mask[in_bounds] = ~self.static_wall_mask[gy[in_bounds], gx[in_bounds]]

            xb_roi = xb_roi[novel_mask]
            yb_roi = yb_roi[novel_mask]

        if xb_roi.size < self.cfg.min_cluster_points:
            self.confirm_count = 0
            self.missed_pile_ticks += 1
            if self.missed_pile_ticks > self.cfg.max_missed_ticks:
                return DockingStepResult(action='NO_NOVEL_POINTS')
            return DockingStepResult(action='WAIT')

        # 3. Cluster remaining novel points left-to-right
        order = np.argsort(yb_roi)
        pts = np.column_stack((xb_roi[order], yb_roi[order]))
        diffs = np.hypot(np.diff(pts[:, 0]), np.diff(pts[:, 1]))
        split_indices = np.where(diffs > 0.35)[0] + 1
        clusters = np.split(pts, split_indices)

        valid_piles = []
        for cluster in clusters:
            ok, span, rough = self._is_valid_snowpile(cluster)
            if ok:
                valid_piles.append((cluster, span, rough))

        if not valid_piles:
            self.confirm_count = 0
            self.missed_pile_ticks += 1
            if self.missed_pile_ticks > self.cfg.max_missed_ticks:
                return DockingStepResult(action='INVALID_CLUSTERS')
            return DockingStepResult(action='WAIT')

        self.missed_pile_ticks = 0

        # Select closest pile weighted slightly toward centerline
        best_cluster, span, rough = min(
            valid_piles,
            key=lambda item: float(np.min(item[0][:, 0])) + 1.2 * abs(float(np.mean(item[0][:, 1]))),
        )
        front_x = float(np.min(best_cluster[:, 0]))
        center_y = float(np.mean(best_cluster[:, 1]))
        clearance = front_x - self.cfg.bumper_x_offset

        # 4. Temporal persistence check in map coordinates
        cand_map_x = front_x * cos_y - center_y * sin_y + rx
        cand_map_y = front_x * sin_y + center_y * cos_y + ry
        if (
            self.last_candidate_map_xy is not None
            and math.hypot(
                cand_map_x - self.last_candidate_map_xy[0],
                cand_map_y - self.last_candidate_map_xy[1],
            ) < 0.25
        ):
            self.confirm_count += 1
        else:
            self.confirm_count = 1
        self.last_candidate_map_xy = (cand_map_x, cand_map_y)

        if self.confirm_count < self.cfg.required_confirm_frames:
            return DockingStepResult(action='WAIT')

        newly_locked = not self.logged_pile_lock
        self.logged_pile_lock = True

        if clearance <= self.cfg.target_standoff:
            return DockingStepResult(
                action='DOCKED',
                front_x=front_x,
                center_y=center_y,
                clearance=clearance,
                span=span,
                roughness=rough,
                cluster_points=len(best_cluster),
                newly_locked=newly_locked,
            )

        bearing = math.atan2(center_y, front_x)
        angular_z = float(max(-0.15, min(0.15, 0.8 * bearing)))
        return DockingStepResult(
            action='CREEP',
            linear_x=float(self.cfg.dock_speed),
            angular_z=angular_z,
            front_x=front_x,
            center_y=center_y,
            clearance=clearance,
            span=span,
            roughness=rough,
            cluster_points=len(best_cluster),
            newly_locked=newly_locked,
        )
