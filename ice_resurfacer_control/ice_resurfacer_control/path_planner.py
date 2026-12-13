"""Pure-Python Phase 2 ice resurfacing path generator and velocity profiler."""

from dataclasses import dataclass
import math
import numpy as np


@dataclass(frozen=True)
class RinkGeometry:
    """Physical ice rink and conditioner geometry (meters)."""

    rink_length: float = 59.99
    rink_width: float = 29.99
    corner_radius: float = 8.5
    conditioner_width: float = 2.13
    conditioner_length: float = 0.75
    conditioner_offset_x: float = -1.09  # Rear of base_link (URDF conditioner_joint origin)
    lane_spacing: float = 1.9
    point_spacing: float = 0.10
    margin_straight: float = 0.02
    margin_corner: float = 0.02
    margin_garage_corner: float = 0.22   # Extra clearance past open garage doorway


@dataclass(frozen=True)
class SpeedProfile:
    """Tiered resurfacing speeds (m/s) and longitudinal acceleration limits (m/s^2)."""

    outer_wall_straight: float = 1.20
    outer_wall_corner: float = 0.75
    garage_corner: float = 0.50
    inner_wall_straight: float = 2.00
    inner_wall_corner: float = 1.40
    sweep_straight: float = 2.50
    sweep_corner: float = 1.50
    exit_arc: float = 1.00
    staging: float = 0.50
    caution: float = 0.50
    max_linear_accel: float = 0.25       # Gentle acceleration on low-friction ice
    max_linear_decel: float = 0.80       # Reactive braking limit for CAUTION / overrides
    path_braking_decel: float = 0.40     # Lookahead pre-braking before every speed drop
    exit_stop_decel: float = 0.20        # Extra-gentle deceleration into Phase 2 -> 3A stop
    exit_stop_speed: float = 0.12        # Near-stop speed at stop trigger (len - 5)


DEFAULT_RINK = RinkGeometry()
DEFAULT_SPEEDS = SpeedProfile()


def sample_line(p1, p2, spacing: float = DEFAULT_RINK.point_spacing):
    """Discretize a straight segment between p1 and p2."""
    x1, y1 = p1
    x2, y2 = p2
    length = math.hypot(x2 - x1, y2 - y1)
    if length == 0.0:
        return [x1], [y1]
    n = max(2, int(length / spacing))
    xs = np.linspace(x1, x2, n)
    ys = np.linspace(y1, y2, n)
    return xs.tolist(), ys.tolist()


def sample_arc(center, radius, start_angle, end_angle, spacing: float = DEFAULT_RINK.point_spacing):
    """Discretize a circular arc."""
    arc_len = radius * abs(end_angle - start_angle)
    if arc_len == 0.0:
        return [center[0] + radius * math.cos(start_angle)], [center[1] + radius * math.sin(start_angle)]
    n = max(5, int(arc_len / spacing))
    angles = np.linspace(start_angle, end_angle, n)
    xs = center[0] + radius * np.cos(angles)
    ys = center[1] + radius * np.sin(angles)
    return xs.tolist(), ys.tolist()


def calculate_dynamic_coord(val, val_start, val_end, base_coord, offset_s, offset_c, sign):
    """Linearly taper board offset from straightaway midpoint toward corner tangents."""
    mid_val = (val_start + val_end) / 2.0
    max_dist = abs(val_end - mid_val)
    if max_dist == 0.0:
        return base_coord + sign * offset_s
    ratio = abs(val - mid_val) / max_dist
    current_offset = offset_s + (offset_c - offset_s) * ratio
    return base_coord + sign * current_offset


def sample_dynamic_line_y_major(
    y1, y2, y_full_start, y_full_end, base_x, offset_s, offset_c, sign,
    spacing: float = DEFAULT_RINK.point_spacing,
):
    length = abs(y2 - y1)
    if length == 0.0:
        x = calculate_dynamic_coord(y1, y_full_start, y_full_end, base_x, offset_s, offset_c, sign)
        return [x], [y1]
    n = max(2, int(length / spacing))
    ys = np.linspace(y1, y2, n)
    xs = [calculate_dynamic_coord(y, y_full_start, y_full_end, base_x, offset_s, offset_c, sign) for y in ys]
    return xs, ys.tolist()


def sample_dynamic_line_x_major(
    x1, x2, x_full_start, x_full_end, base_y, offset_s, offset_c, sign,
    spacing: float = DEFAULT_RINK.point_spacing,
):
    length = abs(x2 - x1)
    if length == 0.0:
        y = calculate_dynamic_coord(x1, x_full_start, x_full_end, base_y, offset_s, offset_c, sign)
        return [x1], [y]
    n = max(2, int(length / spacing))
    xs = np.linspace(x1, x2, n)
    ys = [calculate_dynamic_coord(x, x_full_start, x_full_end, base_y, offset_s, offset_c, sign) for x in xs]
    return xs.tolist(), ys


def append_segment(path_x, path_y, path_v, seg_x, seg_y, target_speed):
    """Append a sampled segment with uniform target speed, removing duplicate join points."""
    if len(path_x) > 0 and len(seg_x) > 0:
        seg_x = seg_x[1:]
        seg_y = seg_y[1:]
    path_x.extend(seg_x)
    path_y.extend(seg_y)
    path_v.extend([target_speed] * len(seg_x))


def generate_wall_lane_change_horizontal(start_x, end_x, start_y, end_y, n_points=40):
    """Smooth cosine S-curve lane shift along the horizontal (X) axis."""
    local_x = np.linspace(0.0, end_x - start_x, n_points)
    progress = np.linspace(0.0, math.pi, n_points)
    y_shift = end_y - start_y
    local_y = (y_shift / 2.0) * (1.0 - np.cos(progress))
    return (start_x + local_x).tolist(), (start_y + local_y).tolist()


def generate_wall_to_sweep_transition(
    x_wall, y_sweep_top, x_sweep_start, corner_speed=DEFAULT_SPEEDS.inner_wall_corner,
    spacing=DEFAULT_RINK.point_spacing,
):
    """90-degree transition arc from the inner west wall onto the first sweep pass."""
    x, y, v = [], [], []
    radius = abs(x_sweep_start - x_wall)
    y_wall_end = y_sweep_top - radius
    sx, sy = sample_arc((x_sweep_start, y_wall_end), radius, math.pi, math.pi / 2.0, spacing=spacing)
    append_segment(x, y, v, sx, sy, corner_speed)
    return x, y, v, y_wall_end


def generate_staging_alignment(
    staging_x, staging_y, target_x, target_y,
    staging_speed=DEFAULT_SPEEDS.staging, spacing=DEFAULT_RINK.point_spacing,
):
    """Smooth cosine lead-in from the Phase 1 arrival pose onto the bottom straightaway Lap 0 line."""
    x, y, v = [], [], []
    span_x = abs(target_x - staging_x)
    n_points = max(15, int(round(span_x / spacing)) + 1)
    tx, ty = generate_wall_lane_change_horizontal(
        start_x=staging_x, end_x=target_x, start_y=staging_y, end_y=target_y, n_points=n_points
    )
    append_segment(x, y, v, tx, ty, staging_speed)
    return x, y, v


def generate_classic_zamboni_sweeps(
    x_limit, y_top_start, y_bottom_start, lane_spacing, num_passes,
    straight_speed=DEFAULT_SPEEDS.sweep_straight, corner_speed=DEFAULT_SPEEDS.sweep_corner,
    spacing=DEFAULT_RINK.point_spacing,
):
    """Classic overlapping horizontal resurfacing passes with 180-degree clockwise end turns."""
    x, y, v = [], [], []
    current_y_top = y_top_start
    current_y_bottom = y_bottom_start

    for i in range(num_passes):
        sx, sy = sample_line((-x_limit, current_y_top), (x_limit, current_y_top), spacing=spacing)
        append_segment(x, y, v, sx, sy, straight_speed)

        radius_east = (current_y_top - current_y_bottom) / 2.0
        center_y_east = (current_y_top + current_y_bottom) / 2.0
        sx, sy = sample_arc(
            (x_limit, center_y_east), radius_east, math.pi / 2.0, -math.pi / 2.0, spacing=spacing
        )
        append_segment(x, y, v, sx, sy, corner_speed)

        sx, sy = sample_line((x_limit, current_y_bottom), (-x_limit, current_y_bottom), spacing=spacing)
        append_segment(x, y, v, sx, sy, straight_speed)

        if i == num_passes - 1:
            break

        next_y_top = current_y_top + lane_spacing
        radius_west = (next_y_top - current_y_bottom) / 2.0
        center_y_west = (next_y_top + current_y_bottom) / 2.0
        sx, sy = sample_arc(
            (-x_limit, center_y_west), radius_west, -math.pi / 2.0, -3.0 * math.pi / 2.0, spacing=spacing
        )
        append_segment(x, y, v, sx, sy, corner_speed)

        current_y_top = next_y_top
        current_y_bottom += lane_spacing

    return x, y, v


def generate_full_wall_lap_bottom(
    offset_straight,
    offset_corner,
    start_x,
    end_x,
    straight_speed=DEFAULT_SPEEDS.outer_wall_straight,
    corner_speed=DEFAULT_SPEEDS.outer_wall_corner,
    bl_corner_speed=None,
    entry_speed=None,
    offset_bl_corner=None,
    corner_radius=DEFAULT_RINK.corner_radius,
    spacing=DEFAULT_RINK.point_spacing,
):
    """Complete clockwise perimeter lap starting and ending on the south straightaway."""
    if bl_corner_speed is None:
        bl_corner_speed = corner_speed
    if entry_speed is None:
        entry_speed = straight_speed
    if offset_bl_corner is None:
        offset_bl_corner = offset_corner

    x, y, v = [], [], []
    r = corner_radius - offset_corner
    r_bl = corner_radius - offset_bl_corner

    cx_tl, cy_tl = -30.0 + corner_radius, 15.0 - corner_radius
    cx_tr, cy_tr = 30.0 - corner_radius, 15.0 - corner_radius
    cx_br, cy_br = 30.0 - corner_radius, -15.0 + corner_radius
    cx_bl, cy_bl = -30.0 + corner_radius, -15.0 + corner_radius

    sx, sy = sample_line((start_x, -15.0 + offset_bl_corner), (cx_bl, -15.0 + offset_bl_corner), spacing=spacing)
    append_segment(x, y, v, sx, sy, entry_speed)
    sx, sy = sample_arc((cx_bl, cy_bl), r_bl, -math.pi / 2.0, -math.pi, spacing=spacing)
    append_segment(x, y, v, sx, sy, bl_corner_speed)

    if abs(offset_bl_corner - offset_corner) > 1e-4:
        y_mid = (cy_bl + cy_tl) / 2.0
        n_taper = max(10, int(round(abs(y_mid - cy_bl) / spacing)) + 1)
        ys_taper = np.linspace(cy_bl, y_mid, n_taper)
        progress = np.linspace(0.0, math.pi, n_taper)
        xs_taper = (-30.0 + offset_bl_corner) + (offset_straight - offset_bl_corner) * 0.5 * (1.0 - np.cos(progress))
        append_segment(x, y, v, xs_taper.tolist(), ys_taper.tolist(), straight_speed)
        sx, sy = sample_dynamic_line_y_major(
            y_mid, cy_tl, cy_bl, cy_tl, -30.0, offset_straight, offset_corner, +1, spacing=spacing
        )
        append_segment(x, y, v, sx, sy, straight_speed)
    else:
        sx, sy = sample_dynamic_line_y_major(
            cy_bl, cy_tl, cy_bl, cy_tl, -30.0, offset_straight, offset_corner, +1, spacing=spacing
        )
        append_segment(x, y, v, sx, sy, straight_speed)

    sx, sy = sample_arc((cx_tl, cy_tl), r, math.pi, math.pi / 2.0, spacing=spacing)
    append_segment(x, y, v, sx, sy, corner_speed)
    sx, sy = sample_dynamic_line_x_major(
        cx_tl, cx_tr, cx_tl, cx_tr, 15.0, offset_straight, offset_corner, -1, spacing=spacing
    )
    append_segment(x, y, v, sx, sy, straight_speed)
    sx, sy = sample_arc((cx_tr, cy_tr), r, math.pi / 2.0, 0.0, spacing=spacing)
    append_segment(x, y, v, sx, sy, corner_speed)
    sx, sy = sample_dynamic_line_y_major(
        cy_tr, cy_br, cy_tr, cy_br, 30.0, offset_straight, offset_corner, -1, spacing=spacing
    )
    append_segment(x, y, v, sx, sy, straight_speed)
    sx, sy = sample_arc((cx_br, cy_br), r, 0.0, -math.pi / 2.0, spacing=spacing)
    append_segment(x, y, v, sx, sy, corner_speed)
    sx, sy = sample_dynamic_line_x_major(
        cx_br, end_x, cx_br, cx_bl, -15.0, offset_straight, offset_corner, +1, spacing=spacing
    )
    append_segment(x, y, v, sx, sy, straight_speed)

    return x, y, v


def apply_lookahead_braking_profile(px, py, pv, decel=DEFAULT_SPEEDS.path_braking_decel):
    """Backward kinematic pass so every speed drop pre-brakes smoothly before the turn."""
    for i in range(len(pv) - 2, -1, -1):
        ds = math.hypot(px[i + 1] - px[i], py[i + 1] - py[i])
        v_allowed = math.sqrt(pv[i + 1] * pv[i + 1] + 2.0 * decel * ds)
        if pv[i] > v_allowed:
            pv[i] = v_allowed


def generate_resurfacing_path(
    start_pose_xy=None,
    rink: RinkGeometry = DEFAULT_RINK,
    speeds: SpeedProfile = DEFAULT_SPEEDS,
):
    """Build the complete Phase 2 resurfacing trajectory (px, py, pv) from arrival pose to exit."""
    px, py, pv = [], [], []

    first_offset_straight = rink.conditioner_width / 2.0 + rink.margin_straight
    first_offset_corner = rink.conditioner_width / 2.0 + rink.margin_corner
    first_offset_garage = rink.conditioner_width / 2.0 + rink.margin_garage_corner

    cx_br = 30.0 - rink.corner_radius
    cx_bl = -30.0 + rink.corner_radius
    cy_tl = 15.0 - rink.corner_radius
    cy_bl = -15.0 + rink.corner_radius

    lap0_start_x = -15.0
    lap0_end_x = -15.0
    lap0_start_y = -15.0 + first_offset_garage

    if start_pose_xy is not None:
        staging_x, staging_y = float(start_pose_xy[0]), float(start_pose_xy[1])
    else:
        staging_x, staging_y = -10.0, -13.0

    # Ensure at least ~4.5 m of westward cosine runway if arrival is further West than -10.5
    if staging_x < lap0_start_x + 1.5:
        lap0_start_x = max(cx_bl, staging_x - 4.5)

    tx0, ty0, tv0 = generate_staging_alignment(
        staging_x=staging_x,
        staging_y=staging_y,
        target_x=lap0_start_x,
        target_y=lap0_start_y,
        staging_speed=speeds.staging,
        spacing=rink.point_spacing,
    )
    px.extend(tx0); py.extend(ty0); pv.extend(tv0)

    # Lap 0: Outer board-hugging lap (extra margin & 0.50 m/s through open garage corner)
    lx0, ly0, lv0 = generate_full_wall_lap_bottom(
        offset_straight=first_offset_straight,
        offset_corner=first_offset_corner,
        start_x=lap0_start_x,
        end_x=lap0_end_x,
        straight_speed=speeds.outer_wall_straight,
        corner_speed=speeds.outer_wall_corner,
        bl_corner_speed=speeds.garage_corner,
        entry_speed=speeds.garage_corner,
        offset_bl_corner=first_offset_garage,
        corner_radius=rink.corner_radius,
        spacing=rink.point_spacing,
    )
    if len(px) > 0 and len(lx0) > 0 and math.hypot(px[-1] - lx0[0], py[-1] - ly0[0]) < 1e-3:
        lx0 = lx0[1:]; ly0 = ly0[1:]; lv0 = lv0[1:]
    px.extend(lx0); py.extend(ly0); pv.extend(lv0)

    lap0_end_y = calculate_dynamic_coord(
        lap0_end_x, cx_br, cx_bl, -15.0, first_offset_straight, first_offset_corner, +1
    )

    offset_1 = first_offset_straight + rink.lane_spacing
    lap1_start_x = -20.0
    lap1_start_y = -15.0 + offset_1

    tx1, ty1 = generate_wall_lane_change_horizontal(
        start_x=lap0_end_x, end_x=lap1_start_x, start_y=lap0_end_y, end_y=lap1_start_y
    )
    append_segment(px, py, pv, tx1, ty1, speeds.inner_wall_corner)

    # Lap 1: Inner wall lap (~2 m clear of boards)
    lx1, ly1, lv1 = generate_full_wall_lap_bottom(
        offset_straight=offset_1,
        offset_corner=offset_1,
        start_x=lap1_start_x,
        end_x=lap1_start_x,
        straight_speed=speeds.inner_wall_straight,
        corner_speed=speeds.inner_wall_corner,
        bl_corner_speed=speeds.inner_wall_corner,
        entry_speed=speeds.inner_wall_corner,
        corner_radius=rink.corner_radius,
        spacing=rink.point_spacing,
    )
    px.extend(lx1); py.extend(ly1); pv.extend(lv1)

    lap1_left_x = -30.0 + offset_1
    y_sweep_top_start = 1.0
    x_sweep_start = -20.0
    sweep_x_limit = 20.0

    tx2, ty2, tv2, lap1_end_y = generate_wall_to_sweep_transition(
        x_wall=lap1_left_x,
        y_sweep_top=y_sweep_top_start,
        x_sweep_start=x_sweep_start,
        corner_speed=speeds.inner_wall_corner,
        spacing=rink.point_spacing,
    )

    r1 = rink.corner_radius - offset_1

    sx, sy = sample_dynamic_line_x_major(
        lap1_start_x, cx_bl, cx_br, cx_bl, -15.0, offset_1, offset_1, +1, spacing=rink.point_spacing
    )
    append_segment(px, py, pv, sx, sy, speeds.inner_wall_straight)

    sx, sy = sample_arc((cx_bl, cy_bl), r1, -math.pi / 2.0, -math.pi, spacing=rink.point_spacing)
    append_segment(px, py, pv, sx, sy, speeds.inner_wall_corner)

    sx, sy = sample_dynamic_line_y_major(
        cy_bl, lap1_end_y, cy_bl, cy_tl, -30.0, offset_1, offset_1, +1, spacing=rink.point_spacing
    )
    append_segment(px, py, pv, sx, sy, speeds.inner_wall_straight)

    px.extend(tx2); py.extend(ty2); pv.extend(tv2)

    sweep_x, sweep_y, sweep_v = generate_classic_zamboni_sweeps(
        x_limit=sweep_x_limit,
        y_top_start=y_sweep_top_start,
        y_bottom_start=-10.4,
        lane_spacing=rink.lane_spacing,
        num_passes=6,
        straight_speed=speeds.sweep_straight,
        corner_speed=speeds.sweep_corner,
        spacing=rink.point_spacing,
    )
    px.extend(sweep_x); py.extend(sweep_y); pv.extend(sweep_v)

    exit_radius = 5.0
    exit_center_x = px[-1]
    exit_center_y = py[-1] - exit_radius

    sx, sy = sample_arc(
        (exit_center_x, exit_center_y), exit_radius, math.pi / 2.0, math.pi, spacing=rink.point_spacing
    )
    append_segment(px, py, pv, sx, sy, speeds.exit_arc)

    # Whole-path backward lookahead braking pass
    apply_lookahead_braking_profile(px, py, pv, decel=speeds.path_braking_decel)

    # Extra-gentle deceleration taper into the Phase 2 -> Phase 3A handoff (stop trigger is len - 5)
    stop_idx = max(0, len(px) - 5)
    v_end = speeds.exit_stop_speed
    for i in range(stop_idx, len(pv)):
        pv[i] = min(pv[i], v_end)
    d_rem = 0.0
    for i in range(stop_idx - 1, -1, -1):
        d_rem += math.hypot(px[i + 1] - px[i], py[i + 1] - py[i])
        v_brake = math.sqrt(v_end * v_end + 2.0 * speeds.exit_stop_decel * d_rem)
        if v_brake >= pv[i]:
            break
        pv[i] = v_brake

    return px, py, pv


def generate_snowpit_reverse_path(
    start_x: float,
    start_y: float,
    target_x: float = -48.0,
    target_y: float = -14.0,
    turn_radius: float = 4.5,
    reverse_speed: float = 0.60,
    stop_speed: float = 0.15,
    brake_decel: float = 0.35,
    spacing: float = 0.10,
):
    """Build a smooth Ackermann reverse trajectory out of the snow pit toward the garage bay.

    Starts facing South (-pi/2) at (start_x, start_y), reverses straight North out of the
    snow pit, arcs 90 degrees CCW (nose rotates South -> East, tail swings West) with
    constant radius >= turn_radius, then reverses straight West to (target_x, arc_end_y)
    so the vehicle finishes aligned facing East (yaw = 0) toward the garage doorway.
    Returns (px, py, pv) where pv holds positive speed magnitudes for reverse Pure Pursuit.
    """
    px, py, pv = [], [], []

    # Stay well clear of the north bay wall (y ~ -7.9 m) even if a large pile stopped docking early
    arc_end_y = min(-10.5, max(float(target_y), float(start_y) + turn_radius))
    arc_start_y = arc_end_y - turn_radius
    cx = float(start_x) - turn_radius
    cy = arc_start_y

    # 1. Straight reverse North out of snow pit
    if arc_start_y - start_y > spacing:
        sx, sy = sample_line((start_x, start_y), (start_x, arc_start_y), spacing=spacing)
        append_segment(px, py, pv, sx, sy, reverse_speed)

    # 2. Smooth 90 deg reverse arc: tail goes North -> West, nose rotates -pi/2 -> 0 (East)
    sx, sy = sample_arc((cx, cy), turn_radius, 0.0, math.pi / 2.0, spacing=spacing)
    append_segment(px, py, pv, sx, sy, reverse_speed)

    # 3. Straight reverse West to straighten steering and line up with garage doorway
    end_x = max(-49.5, min(float(target_x), cx - 1.5))
    if cx - end_x > spacing:
        sx, sy = sample_line((cx, arc_end_y), (end_x, arc_end_y), spacing=spacing)
        append_segment(px, py, pv, sx, sy, reverse_speed)

    # Smooth deceleration taper into the final stop (finish trigger is len - 5)
    stop_idx = max(0, len(px) - 5)
    for i in range(stop_idx, len(pv)):
        pv[i] = min(pv[i], stop_speed)
    apply_lookahead_braking_profile(px, py, pv, decel=brake_decel)

    return px, py, pv
