"""Unit tests for core pure-Python autonomy modules and mission_params.yaml integrity."""

import math
import os
import re
import sys
from types import SimpleNamespace

import numpy as np
import yaml

PKG_ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), '..'))
if PKG_ROOT not in sys.path:
    sys.path.insert(0, PKG_ROOT)

from ice_resurfacer_control.coverage_tracker import IceCoverageTracker
from ice_resurfacer_control.geometry_utils import dilate_mask, normalize_angle, quat_to_yaw
from ice_resurfacer_control.path_planner import (
    DEFAULT_RINK,
    DEFAULT_SPEEDS,
    generate_resurfacing_path,
    generate_snowpit_reverse_path,
)
from ice_resurfacer_control.pure_pursuit import PurePursuitController
from ice_resurfacer_control.snowpile_detector import SnowpileConfig, SnowpileDetector


# ============================================================
# GEOMETRY UTILS
# ============================================================
def test_normalize_angle_wraps_to_pi():
    assert math.isclose(normalize_angle(0.0), 0.0, abs_tol=1e-9)
    assert math.isclose(normalize_angle(3.0 * math.pi), math.pi, abs_tol=1e-9) or math.isclose(
        normalize_angle(3.0 * math.pi), -math.pi, abs_tol=1e-9
    )
    assert math.isclose(normalize_angle(-2.5 * math.pi), -0.5 * math.pi, abs_tol=1e-9)
    assert math.isclose(normalize_angle(2.25 * math.pi), 0.25 * math.pi, abs_tol=1e-9)


def test_quat_to_yaw_roundtrip():
    for deg in (-179, -90, -45, 0, 30, 90, 179):
        yaw = math.radians(deg)
        q = SimpleNamespace(x=0.0, y=0.0, z=math.sin(yaw / 2.0), w=math.cos(yaw / 2.0))
        assert math.isclose(quat_to_yaw(q), yaw, abs_tol=1e-9)


def test_dilate_mask_square_expansion():
    mask = np.zeros((15, 15), dtype=bool)
    mask[7, 7] = True
    assert np.array_equal(dilate_mask(mask, 0), mask)

    dilated = dilate_mask(mask, 2)
    assert int(np.count_nonzero(dilated)) == 25  # (2*2 + 1)^2
    assert dilated[5:10, 5:10].all()
    assert not dilated[4, 7] and not dilated[10, 7]


# ============================================================
# PATH PLANNER & BRAKING PROFILE
# ============================================================
def test_resurfacing_path_continuity_and_bounds():
    px, py, pv = generate_resurfacing_path(start_pose_xy=(-10.0, -13.0))
    px = np.asarray(px)
    py = np.asarray(py)
    pv = np.asarray(pv)

    assert len(px) > 5000
    assert np.all(np.isfinite(px)) and np.all(np.isfinite(py)) and np.all(np.isfinite(pv))
    assert math.isclose(px[0], -10.0, abs_tol=1e-6)
    assert math.isclose(py[0], -13.0, abs_tol=1e-6)

    ds = np.hypot(np.diff(px), np.diff(py))
    assert float(ds.max()) < 0.20  # No step jumps between segments

    # Entire path stays strictly inside the 60x30 rink
    assert float(np.max(np.abs(px))) < 30.0
    assert float(np.max(np.abs(py))) < 15.0


def test_garage_corner_keeps_front_left_bumper_inside_boards():
    px, py, pv = generate_resurfacing_path(start_pose_xy=(-10.0, -13.0))
    px = np.asarray(px)
    py = np.asarray(py)

    cx_bl = -30.0 + DEFAULT_RINK.corner_radius
    cy_bl = -15.0 + DEFAULT_RINK.corner_radius

    # Select Lap 0 BL garage corner arc (first ~300 points where x < cx_bl and y < cy_bl)
    lap0_bl = np.where((px[:350] < cx_bl) & (py[:350] < cy_bl))[0]
    assert len(lap0_bl) > 20

    radii = np.hypot(px[lap0_bl] - cx_bl, py[lap0_bl] - cy_bl)
    r_bl = float(np.max(radii))

    # Swept radius of outermost front-left bumper (2.62, 0.85) and roller (2.53, 0.78)
    r_bumper = math.hypot(2.62, r_bl + 0.85)
    r_roller = math.hypot(2.53, r_bl + 0.78)
    assert r_bumper < DEFAULT_RINK.corner_radius, f'Front-left bumper exceeds boards: {r_bumper:.3f} m'
    assert r_roller < DEFAULT_RINK.corner_radius - 0.08


def test_lookahead_braking_profile_respects_decel_limit():
    px, py, pv = generate_resurfacing_path(start_pose_xy=(-10.0, -13.0))
    px, py, pv = np.asarray(px), np.asarray(py), np.asarray(pv)

    ds = np.hypot(np.diff(px), np.diff(py))
    max_decel = 0.0
    for i in range(len(ds)):
        if ds[i] > 1e-4 and pv[i + 1] < pv[i]:
            a = (pv[i] ** 2 - pv[i + 1] ** 2) / (2.0 * ds[i])
            max_decel = max(max_decel, a)

    assert max_decel <= DEFAULT_SPEEDS.path_braking_decel + 1e-3
    # Exit stop trigger (len - 5) must already be down to exit_stop_speed
    assert math.isclose(pv[-5], DEFAULT_SPEEDS.exit_stop_speed, abs_tol=1e-3)


def test_westward_arrival_fallback_stays_smooth():
    px, py, _ = generate_resurfacing_path(start_pose_xy=(-16.0, -13.0))
    # Lead-in must move strictly West (decreasing X), never jumping backwards East
    assert px[0] == -16.0
    assert np.all(np.diff(px[:45]) <= 1e-9)
    ds = np.hypot(np.diff(px[:60]), np.diff(py[:60]))
    assert float(ds.max()) < 0.20


# ============================================================
# PURE PURSUIT CONTROLLER
# ============================================================
def test_pure_pursuit_ramp_steering_and_completion():
    px = np.linspace(0.0, 20.0, 201)
    py = np.zeros_like(px)
    pv = np.full_like(px, 2.0)

    pp = PurePursuitController(speeds=DEFAULT_SPEEDS)
    pp.set_path(px, py, pv, initial_speed=0.40, now_sec=1.0)

    # Acceleration ramp check over dt=0.1s (+0.25 m/s^2 -> +0.025 m/s)
    fin, vx, wz = pp.compute_command(0.0, 0.0, 0.0, now_sec=1.1)
    assert not fin
    assert math.isclose(vx, 0.425, abs_tol=1e-4)
    assert math.isclose(wz, 0.0, abs_tol=1e-4)

    # Robot shifted right (y = -0.5) should steer LEFT (+wz) back to y=0
    fin, vx, wz = pp.compute_command(0.5, -0.5, 0.0, now_sec=1.2)
    assert not fin and wz > 0.0

    # Caution speed cap clamps speed downward via max_linear_decel
    pp.current_cmd_v = 1.5
    fin, vx, _ = pp.compute_command(2.0, 0.0, 0.0, now_sec=1.3, speed_cap=0.5)
    assert math.isclose(vx, 1.5 - DEFAULT_SPEEDS.max_linear_decel * 0.1, abs_tol=1e-4)

    # Completion trigger near end of path
    pp.current_index = len(px) - 7
    fin_end, vx_end, wz_end = pp.compute_command(19.7, 0.0, 0.0, now_sec=1.4)
    assert fin_end and vx_end == 0.0 and wz_end == 0.0


def test_phase3c_snowpit_reverse_closed_loop_ackermann():
    """Verify Phase 3C reverse path + reverse Pure Pursuit converges inside the bay."""
    for start_y in (-22.5, -20.0, -17.5):
        px, py, pv = generate_snowpit_reverse_path(
            start_x=-41.5,
            start_y=start_y,
            target_x=-48.0,
            target_y=-14.0,
        )
        pp = PurePursuitController(speeds=DEFAULT_SPEEDS)
        t = 0.0
        dt = 0.05
        pp.set_path(px, py, pv, initial_speed=0.0, now_sec=t, reverse=True)

        x, y, yaw = -41.5, start_y, -math.pi / 2.0
        finished = False
        for _ in range(1200):  # up to 60 s
            t += dt
            finished, vx, wz = pp.compute_command(x, y, yaw, now_sec=t)
            if finished:
                break
            assert vx <= 0.0, f'Expected reverse velocity, got {vx}'
            # Apply the exact drive_bridge Ackermann R_min=3.60 m clamp
            abs_vx = abs(vx)
            if abs_vx >= 0.04:
                max_wz = abs_vx / 3.60
                wz = max(-max_wz, min(max_wz, wz))
            else:
                wz = 0.0
            x += vx * math.cos(yaw) * dt
            y += vx * math.sin(yaw) * dt
            yaw = normalize_angle(yaw + wz * dt)
            # Must remain strictly inside concrete bay free space (x in [-52.9,-38], y in [-25.7,-7.9])
            assert -51.0 <= x <= -39.5, f'X left bay bounds: {x:.2f}'
            assert -25.0 <= y <= -9.5, f'Y left bay bounds: {y:.2f}'

        assert finished, f'Reverse pursuit did not finish from start_y={start_y}'
        assert math.hypot(x - px[-1], y - py[-1]) < 0.75
        assert abs(normalize_angle(yaw - 0.0)) < math.radians(10.0), (
            f'Final heading not aligned East toward garage: {math.degrees(yaw):.1f} deg'
        )


# ============================================================
# ORIENTED RECTANGULAR COVERAGE TRACKER
# ============================================================
def test_coverage_tracker_oriented_rectangle_and_no_sweep_gaps():
    cov = IceCoverageTracker(rink=DEFAULT_RINK)
    assert cov.completion_percent() == 0.0

    # Rounded corner outside R=8.5 must be excluded (-1)
    assert cov.grid[0, 0] == -1
    # Center ice must start uncleaned (0)
    assert cov.grid[cov.height_cells // 2, cov.width_cells // 2] == 0

    # Single stamp at origin facing East: conditioner at x=-1.09, length=0.75, width=2.13
    cov.paint_conditioner(0.0, 0.0, 0.0)
    ys, xs = np.where(cov.grid == 100)
    wx = cov.origin_x + xs * cov.resolution
    wy = cov.origin_y + ys * cov.resolution
    # Must NOT paint a 2.13m-long circle along X (should stay tight within ~0.75m fore/aft)
    assert float(wx.max() - wx.min()) <= 0.85
    assert float(wy.max() - wy.min()) >= 1.90

    # Reset restores 0% while keeping outside cells -1
    cov.reset()
    assert cov.completion_percent() == 0.0
    assert cov.grid[0, 0] == -1

    # Full-speed 2.50 m/s @ 20 Hz sweep (0.125 m step) must leave 0 missed cells
    for x in np.arange(-5.0, 5.0, 0.125):
        cov.paint_conditioner(float(x), 0.0, 0.0)
    sub = cov.grid[141:160, 250:330]  # y in [-0.9, +0.9], x in [-5, +3]
    assert int(np.count_nonzero(sub == 0)) == 0


# ============================================================
# SNOWPILE DETECTOR (STATIC-MAP SUBTRACTION + ROUGHNESS + LOCK)
# ============================================================
def _make_scan(angle_min, angle_inc, n_rays, ranges_fn):
    angles = angle_min + np.arange(n_rays, dtype=np.float32) * angle_inc
    ranges = np.full(n_rays, 30.0, dtype=np.float32)
    for i, a in enumerate(angles):
        r = ranges_fn(float(a))
        if r is not None:
            ranges[i] = r
    return ranges


def test_snowpile_detector_rejects_flat_wall_and_locks_rough_pile():
    cfg = SnowpileConfig()
    det = SnowpileDetector(cfg)
    n_rays = 360
    ang_min = -math.pi
    ang_inc = 2.0 * math.pi / n_rays

    # 1. Perfectly flat wall 4.5 m ahead (x_base = 4.5 / cos(a)) -> roughness ~ 0 -> rejected
    flat_ranges = _make_scan(ang_min, ang_inc, n_rays, lambda a: (4.5 / math.cos(a)) if abs(a) < 0.22 else None)
    for _ in range(cfg.required_confirm_frames + 2):
        res_flat = det.process_scan(flat_ranges, ang_min, ang_inc, 0.1, 50.0, -41.5, -17.0, -math.pi / 2.0)
    assert res_flat.action == 'WAIT'

    # 2. Curved/rough snowpile 4.5 m ahead -> WAIT for 4 frames, CREEP + newly_locked on frame 5
    det.reset()
    rough_ranges = _make_scan(
        ang_min, ang_inc, n_rays, lambda a: (4.5 + 0.25 * (a / 0.22) ** 2) if abs(a) < 0.22 else None
    )
    for frame in range(cfg.required_confirm_frames - 1):
        res = det.process_scan(rough_ranges, ang_min, ang_inc, 0.1, 50.0, -41.5, -17.0, -math.pi / 2.0)
        assert res.action == 'WAIT', f'Locked too early on frame {frame}'

    res_lock = det.process_scan(rough_ranges, ang_min, ang_inc, 0.1, 50.0, -41.5, -17.0, -math.pi / 2.0)
    assert res_lock.action == 'CREEP'
    assert res_lock.newly_locked is True
    assert math.isclose(res_lock.linear_x, cfg.dock_speed)

    # 3. Closer rough pile inside target_standoff (front_x = 2.95 -> clearance = 0.40 <= 0.50) -> DOCKED
    det.reset()
    close_ranges = _make_scan(
        ang_min, ang_inc, n_rays, lambda a: (2.95 + 0.25 * (a / 0.30) ** 2) if abs(a) < 0.30 else None
    )
    res_dock = None
    for _ in range(cfg.required_confirm_frames):
        res_dock = det.process_scan(close_ranges, ang_min, ang_inc, 0.1, 50.0, -41.5, -19.0, -math.pi / 2.0)
    assert res_dock.action == 'DOCKED'
    assert res_dock.clearance <= cfg.target_standoff

    # 4. Fallback hard Y stop
    res_fb = det.process_scan(rough_ranges, ang_min, ang_inc, 0.1, 50.0, -41.5, -25.6, -math.pi / 2.0)
    assert res_fb.action == 'FALLBACK_Y'


def test_snowpile_detector_static_map_subtraction():
    cfg = SnowpileConfig(wall_subtraction_margin=0.20)
    det = SnowpileDetector(cfg)

    # Build a 10x10 m map around the snow pit (origin -46, -26, res 0.1 m) with a wall at y = -21.5
    grid = np.zeros((100, 100), dtype=np.int8)
    wall_row = int(round((-21.5 - (-26.0)) / 0.1))  # row 45
    grid[wall_row, :] = 100
    det.set_static_map(grid, resolution=0.1, origin_x=-46.0, origin_y=-26.0)

    n_rays = 360
    ang_min = -math.pi
    ang_inc = 2.0 * math.pi / n_rays
    # Rough cluster sitting right on y = -21.5 (robot at y = -17.0 facing South -> range ~ 4.5 m)
    wall_hit_ranges = _make_scan(
        ang_min, ang_inc, n_rays, lambda a: (4.5 + 0.08 * (a / 0.22) ** 2) if abs(a) < 0.22 else None
    )
    res = det.process_scan(wall_hit_ranges, ang_min, ang_inc, 0.1, 50.0, -41.5, -17.0, -math.pi / 2.0)
    assert res.action == 'WAIT'
    assert det.missed_pile_ticks == 1  # Subtracted cleanly as static wall


# ============================================================
# MISSION_PARAMS.YAML INTEGRITY
# ============================================================
def test_mission_params_yaml_matches_all_node_declarations():
    yaml_path = os.path.join(PKG_ROOT, 'config', 'mission_params.yaml')
    with open(yaml_path, 'r', encoding='utf-8') as f:
        cfg = yaml.safe_load(f)

    node_files = {
        'Zamboni_AI': 'autonomy_seq.py',
        'obstacle_detection': 'obstacle_detection.py',
        'drive_bridge': 'drive_bridge.py',
        'conditioner_manager': 'conditioner_manager.py',
        'yolo_vision': 'vision_node.py',
        'position_error': 'position_error.py',
    }
    src_dir = os.path.join(PKG_ROOT, 'ice_resurfacer_control')

    for node_name, filename in node_files.items():
        assert node_name in cfg, f'Missing section {node_name} in mission_params.yaml'
        with open(os.path.join(src_dir, filename), 'r', encoding='utf-8') as f:
            src = f.read()
        declared = set(re.findall(r"declare_parameter\(['\"]([^'\"]+)['\"]", src))
        yaml_keys = set(cfg[node_name]['ros__parameters'].keys())
        undeclared = yaml_keys - declared
        assert not undeclared, f'Undeclared YAML keys in {node_name}: {undeclared}'

    # Ensure snow-pit ROI stays identical between Zamboni_AI and obstacle_detection
    z_p = cfg['Zamboni_AI']['ros__parameters']
    o_p = cfg['obstacle_detection']['ros__parameters']
    for key in ('pit_x_min', 'pit_x_max', 'pit_y_min', 'pit_y_max'):
        assert z_p[key] == o_p[key], f'Snow-pit ROI mismatch on {key}: {z_p[key]} vs {o_p[key]}'


def test_no_hardcoded_home_paths_in_configs():
    repo_root = os.path.abspath(os.path.join(PKG_ROOT, '..'))
    config_files = [
        os.path.join(PKG_ROOT, 'config', 'mission_params.yaml'),
        os.path.join(repo_root, 'ice_resurfacer_nav', 'config', 'nav2_params.yaml'),
    ]
    for path in config_files:
        with open(path, 'r', encoding='utf-8') as f:
            content = f.read()
        assert '/home/' not in content, f'Hardcoded /home/ path found in {path}'

