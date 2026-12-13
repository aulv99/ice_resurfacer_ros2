"""Pure-Python Phase 2 Pure Pursuit lateral + ramped longitudinal controller."""

import math
import numpy as np

from .geometry_utils import normalize_angle
from .path_planner import DEFAULT_SPEEDS, SpeedProfile


class PurePursuitController:
    """Tracks a dense 2D reference trajectory with speed-scaled lookahead and accel/decel ramps."""

    def __init__(
        self,
        speeds: SpeedProfile = DEFAULT_SPEEDS,
        search_window: int = 30,
        finish_margin: int = 5,
        min_lookahead: float = 1.6,
        max_lookahead: float = 2.6,
        lookahead_gain: float = 1.4,
    ):
        self.speeds = speeds
        self.search_window = search_window
        self.finish_margin = finish_margin
        self.min_lookahead = min_lookahead
        self.max_lookahead = max_lookahead
        self.lookahead_gain = lookahead_gain

        self.path_x = np.empty(0, dtype=np.float64)
        self.path_y = np.empty(0, dtype=np.float64)
        self.path_v = np.empty(0, dtype=np.float64)
        self.current_index = 0
        self.current_cmd_v = 0.0
        self.last_cmd_time_sec = None
        self.reverse = False

    def set_path(self, px, py, pv, initial_speed: float = 0.0, now_sec=None, reverse: bool = False):
        """Load a new trajectory and seed longitudinal velocity for bump-free handoff."""
        self.path_x = np.asarray(px, dtype=np.float64)
        self.path_y = np.asarray(py, dtype=np.float64)
        self.path_v = np.asarray(pv, dtype=np.float64)
        self.current_index = 0
        self.reverse = bool(reverse)
        self.current_cmd_v = max(0.0, min(self.speeds.staging, abs(float(initial_speed))))
        self.last_cmd_time_sec = now_sec

    def reset_velocity(self):
        """Reset ramped speed state on pause/stop."""
        self.current_cmd_v = 0.0
        self.last_cmd_time_sec = None

    def compute_command(self, rx: float, ry: float, ryaw: float, now_sec: float, speed_cap=None):
        """Compute (finished, linear_x, angular_z) for the current map pose."""
        n = len(self.path_x)
        if n == 0:
            return True, 0.0, 0.0

        # Local forward search window prevents jumping across overlapping lanes
        start_idx = self.current_index
        end_idx = min(start_idx + self.search_window, n)
        dx_arr = self.path_x[start_idx:end_idx] - rx
        dy_arr = self.path_y[start_idx:end_idx] - ry
        local_closest = int(np.argmin(dx_arr * dx_arr + dy_arr * dy_arr))
        self.current_index = start_idx + local_closest

        if self.current_index >= n - self.finish_margin:
            return True, 0.0, 0.0

        lookahead_dist = max(
            self.min_lookahead,
            min(self.max_lookahead, self.current_cmd_v * self.lookahead_gain),
        )

        lookahead_idx = self.current_index
        while lookahead_idx < n - 1:
            dist = math.hypot(self.path_x[lookahead_idx] - rx, self.path_y[lookahead_idx] - ry)
            if dist >= lookahead_dist:
                break
            lookahead_idx += 1

        target_x = float(self.path_x[lookahead_idx])
        target_y = float(self.path_y[lookahead_idx])
        desired_v = float(self.path_v[self.current_index])

        if speed_cap is not None:
            desired_v = min(desired_v, float(speed_cap))

        if self.last_cmd_time_sec is None:
            dt = 0.0
        else:
            dt = now_sec - self.last_cmd_time_sec
            if dt < 0.0 or dt > 0.5:
                dt = 0.0
        self.last_cmd_time_sec = now_sec

        if desired_v > self.current_cmd_v:
            self.current_cmd_v = min(desired_v, self.current_cmd_v + self.speeds.max_linear_accel * dt)
        elif desired_v < self.current_cmd_v:
            self.current_cmd_v = max(desired_v, self.current_cmd_v - self.speeds.max_linear_decel * dt)

        travel_yaw = normalize_angle(ryaw + math.pi) if self.reverse else ryaw
        alpha = normalize_angle(math.atan2(target_y - ry, target_x - rx) - travel_yaw)
        curvature = (2.0 * math.sin(alpha)) / lookahead_dist
        angular_z = self.current_cmd_v * curvature
        linear_x = -self.current_cmd_v if self.reverse else self.current_cmd_v

        return False, float(linear_x), float(angular_z)
