"""Shared 2D geometry, quaternion, and occupancy-grid helpers."""

import math
import numpy as np


def normalize_angle(angle: float) -> float:
    """Wrap an angle in radians into [-pi, pi]."""
    return math.atan2(math.sin(angle), math.cos(angle))


def quat_to_yaw(q) -> float:
    """Extract 2D yaw (rad) from any quaternion-like object with x, y, z, w."""
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


def yaw_to_quat(yaw: float):
    """Build a geometry_msgs/Quaternion for a flat 2D yaw angle (rad)."""
    from geometry_msgs.msg import Quaternion

    q = Quaternion()
    q.x = 0.0
    q.y = 0.0
    q.z = math.sin(yaw / 2.0)
    q.w = math.cos(yaw / 2.0)
    return q


def dilate_mask(mask: np.ndarray, radius_cells: int) -> np.ndarray:
    """Separable 2D binary dilation using pure NumPy."""
    if radius_cells <= 0:
        return mask
    padded_x = np.pad(
        mask, ((0, 0), (radius_cells, radius_cells)), mode='constant', constant_values=False
    )
    horiz = np.zeros_like(mask)
    for dx in range(2 * radius_cells + 1):
        horiz |= padded_x[:, dx:dx + mask.shape[1]]

    padded_y = np.pad(
        horiz, ((radius_cells, radius_cells), (0, 0)), mode='constant', constant_values=False
    )
    vert = np.zeros_like(mask)
    for dy in range(2 * radius_cells + 1):
        vert |= padded_y[dy:dy + mask.shape[0], :]
    return vert
