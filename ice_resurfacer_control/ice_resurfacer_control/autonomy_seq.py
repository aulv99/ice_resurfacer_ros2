import math
import os
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from geometry_msgs.msg import PoseStamped, Quaternion, Twist
from nav_msgs.msg import Path, Odometry, OccupancyGrid
from sensor_msgs.msg import JointState, LaserScan
from visualization_msgs.msg import Marker
from nav2_msgs.action import FollowPath, NavigateToPose
from nav2_msgs.msg import SpeedLimit
from action_msgs.msg import GoalStatus
from rclpy.qos import QoSProfile, QoSDurabilityPolicy, QoSReliabilityPolicy, qos_profile_sensor_data
from control_msgs.action import FollowJointTrajectory
from trajectory_msgs.msg import JointTrajectoryPoint
from std_msgs.msg import String, Float32
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformListener
from tf2_ros import TransformException

# ============================================================
# RINK & ZAMBONI PARAMETERS
# ============================================================
RINK_LENGTH = 59.99
RINK_WIDTH = 29.99
CORNER_RADIUS = 8.5
CONDITIONER_WIDTH = 2.13
CONDITIONER_LENGTH = 0.75
CONDITIONER_OFFSET_X = -1.09  # Rear of base_link (matches URDF conditioner_joint origin)
CONDITIONER_DOWN_THRESHOLD = 0.15  # Joint position (0.0=up, 0.2=down) to gate coverage painting
LANE_SPACING = 1.9          
SAFETY_MARGIN = 0.10
POINT_SPACING = 0.10

# --- THE SPEED PROFILES ---
OUTER_WALL_STRAIGHT_SPEED = 1.20
OUTER_WALL_CORNER_SPEED = 0.75
GARAGE_CORNER_SPEED = 0.50
INNER_WALL_STRAIGHT_SPEED = 2.00
INNER_WALL_CORNER_SPEED = 1.40
SWEEP_STRAIGHT_SPEED = 2.50
SWEEP_CORNER_SPEED = 1.50
EXIT_ARC_SPEED = 1.00
STAGING_SPEED = 0.50
CAUTION_SPEED = 0.50

MAX_LINEAR_ACCEL = 0.25    # m/s^2 (gentle acceleration on low-friction ice)
MAX_LINEAR_DECEL = 0.80    # m/s^2 (reactive braking limit for CAUTION / overrides)
PATH_BRAKING_DECEL = 0.40  # m/s^2 (lookahead pre-braking before every speed drop)

# ============================================================
# GEOMETRY HELPERS 
# ============================================================

# sample_line draws a simple straight line between two points and chops it up into 10 cm dots
# takes two points and point spacing as parameters and return a list of points
def sample_line(p1, p2, spacing=POINT_SPACING):
    x1, y1 = p1
    x2, y2 = p2
    length = math.hypot(x2 - x1, y2 - y1)
    if length == 0:
        return [x1], [y1]
    n = max(2, int(length / spacing))
    xs = np.linspace(x1, x2, n)
    ys = np.linspace(y1, y2, n)
    return xs.tolist(), ys.tolist()

# sample_arc draws a curved circular path and chops it into 10 cm dots
def sample_arc(center, radius, start_angle, end_angle, spacing=POINT_SPACING):
    arc_len = radius * abs(end_angle - start_angle)
    if arc_len == 0:
        return [center[0] + radius * math.cos(start_angle)], [center[1] + radius * math.sin(start_angle)]
    n = max(5, int(arc_len / spacing))
    angles = np.linspace(start_angle, end_angle, n)
    xs = center[0] + radius * np.cos(angles)
    ys = center[1] + radius * np.sin(angles)
    return xs.tolist(), ys.tolist()

# calculate_dynamic_coord is a "taper" calculator. It calculates exactly how far the robot 
# should drift outward as it drives down a straightaway toward a corner
def calculate_dynamic_coord(val, val_start, val_end, base_coord, offset_s, offset_c, sign):
    mid_val = (val_start + val_end) / 2.0
    max_dist = abs(val_end - mid_val)
    if max_dist == 0: return base_coord + sign * offset_s
    
    ratio = abs(val - mid_val) / max_dist
    current_offset = offset_s + (offset_c - offset_s) * ratio
    return base_coord + sign * current_offset

# sample_dynamic_line_y_major draws a vertical straigh line (like the left/right rink boards)
# where the X coordinate slowly shifts using the taper calculator
def sample_dynamic_line_y_major(y1, y2, y_full_start, y_full_end, base_x, offset_s, offset_c, sign, spacing=POINT_SPACING):
    length = abs(y2 - y1)
    if length == 0:
        x = calculate_dynamic_coord(y1, y_full_start, y_full_end, base_x, offset_s, offset_c, sign)
        return [x], [y1]
    n = max(2, int(length / spacing))
    ys = np.linspace(y1, y2, n)
    xs = [calculate_dynamic_coord(y, y_full_start, y_full_end, base_x, offset_s, offset_c, sign) for y in ys]
    return xs, ys.tolist()

# sample_dynamic_line_x_major draws a vertical straigh line (like the left/right rink boards)
# where the Y coordinate slowly shifts using the taper calculator
def sample_dynamic_line_x_major(x1, x2, x_full_start, x_full_end, base_y, offset_s, offset_c, sign, spacing=POINT_SPACING):
    length = abs(x2 - x1)
    if length == 0:
        y = calculate_dynamic_coord(x1, x_full_start, x_full_end, base_y, offset_s, offset_c, sign)
        return [x1], [y]
    n = max(2, int(length / spacing))
    xs = np.linspace(x1, x2, n)
    ys = [calculate_dynamic_coord(x, x_full_start, x_full_end, base_y, offset_s, offset_c, sign) for x in xs]
    return xs.tolist(), ys

# append_segment attaches a new segment of dots to the master array while assigning a specific
# speed to the segment. Deletes first dot to prevent overlapping duplicates
def append_segment(path_x, path_y, path_v, seg_x, seg_y, target_speed):
    if len(path_x) > 0 and len(seg_x) > 0:
        seg_x = seg_x[1:]
        seg_y = seg_y[1:]
    path_x.extend(seg_x)
    path_y.extend(seg_y)
    path_v.extend([target_speed] * len(seg_x))

# ============================================================
# RESURFACING PATTERNS
# ============================================================

# generate_wall_lane_change_horizontal creates a smooth cosine-based S-curve to shift the
# Zamboni sideways into the next lane
def generate_wall_lane_change_horizontal(start_x, end_x, start_y, end_y, n_points=40):
    local_x = np.linspace(0.0, end_x - start_x, n_points)
    progress = np.linspace(0, math.pi, n_points)
    
    y_shift = end_y - start_y
    local_y = (y_shift / 2.0) * (1 - np.cos(progress))
    
    x = start_x + local_x
    y = start_y + local_y
    return x.tolist(), y.tolist()

# generate_wall_to_sweep_transition Calculates a perfect 90-degree corner to move the robot 
# off the outer wall laps and align it for the inner sweeping pattern.
def generate_wall_to_sweep_transition(x_wall, y_sweep_top, x_sweep_start, corner_speed=INNER_WALL_CORNER_SPEED):
    x = []
    y = []
    v = []
    radius = abs(x_sweep_start - x_wall)
    y_wall_end = y_sweep_top - radius
    center_x = x_sweep_start
    center_y = y_wall_end
    
    sx, sy = sample_arc((center_x, center_y), radius, math.pi, math.pi/2)
    append_segment(x, y, v, sx, sy, corner_speed)
    
    return x, y, v, y_wall_end

# generate_staging_alignment calculates a smooth cosine wall-approach lane shift
# from the robot's Phase 1 arrival pose onto the bottom straightaway Lap 0 line.
def generate_staging_alignment(staging_x, staging_y, target_x, target_y):
    x, y, v = [], [], []
    span_x = abs(target_x - staging_x)
    n_points = max(15, int(round(span_x / POINT_SPACING)) + 1)

    tx, ty = generate_wall_lane_change_horizontal(
        start_x=staging_x, end_x=target_x, start_y=staging_y, end_y=target_y, n_points=n_points
    )
    append_segment(x, y, v, tx, ty, STAGING_SPEED)

    return x, y, v

# generate_classic_zamboni_sweeps ontains the loop that draws the repeating horizontal
# passes with 180-degree right-hand turns to clean the center of the ice.
def generate_classic_zamboni_sweeps(x_limit, y_top_start, y_bottom_start, lane_spacing, num_passes):
    x, y, v = [], [], []
    current_y_top = y_top_start
    current_y_bottom = y_bottom_start

    for i in range(num_passes):
        sx, sy = sample_line((-x_limit, current_y_top), (x_limit, current_y_top))
        append_segment(x, y, v, sx, sy, SWEEP_STRAIGHT_SPEED)

        radius_east = (current_y_top - current_y_bottom) / 2.0
        center_y_east = (current_y_top + current_y_bottom) / 2.0
        sx, sy = sample_arc((x_limit, center_y_east), radius_east, math.pi/2, -math.pi/2)
        append_segment(x, y, v, sx, sy, SWEEP_CORNER_SPEED)

        sx, sy = sample_line((x_limit, current_y_bottom), (-x_limit, current_y_bottom))
        append_segment(x, y, v, sx, sy, SWEEP_STRAIGHT_SPEED)

        if i == num_passes - 1:
            break

        next_y_top = current_y_top + lane_spacing
        radius_west = (next_y_top - current_y_bottom) / 2.0
        center_y_west = (next_y_top + current_y_bottom) / 2.0
        sx, sy = sample_arc((-x_limit, center_y_west), radius_west, -math.pi/2, -3*math.pi/2)
        append_segment(x, y, v, sx, sy, SWEEP_CORNER_SPEED)

        current_y_top = next_y_top
        current_y_bottom += lane_spacing

    return x, y, v

# generate_full_wall_lap_bottom drives exactly one complete lap around the outer boards. 
# It pieces together four straightaways and four corners, starting and ending perfectly on the bottom straight.
def generate_full_wall_lap_bottom(
    offset_straight,
    offset_corner,
    start_x,
    end_x,
    straight_speed=OUTER_WALL_STRAIGHT_SPEED,
    corner_speed=OUTER_WALL_CORNER_SPEED,
    bl_corner_speed=None,
    entry_speed=None,
    offset_bl_corner=None,
):
    if bl_corner_speed is None:
        bl_corner_speed = corner_speed
    if entry_speed is None:
        entry_speed = straight_speed
    if offset_bl_corner is None:
        offset_bl_corner = offset_corner

    x, y, v = [], [], []
    r = CORNER_RADIUS - offset_corner
    r_bl = CORNER_RADIUS - offset_bl_corner

    cx_tl, cy_tl = -30 + CORNER_RADIUS, 15 - CORNER_RADIUS
    cx_tr, cy_tr = 30 - CORNER_RADIUS, 15 - CORNER_RADIUS
    cx_br, cy_br = 30 - CORNER_RADIUS, -15 + CORNER_RADIUS
    cx_bl, cy_bl = -30 + CORNER_RADIUS, -15 + CORNER_RADIUS

    # Entry straight into BL garage corner holds offset_bl_corner so there is no lateral jump
    sx, sy = sample_line((start_x, -15.0 + offset_bl_corner), (cx_bl, -15.0 + offset_bl_corner))
    append_segment(x, y, v, sx, sy, entry_speed)
    sx, sy = sample_arc((cx_bl, cy_bl), r_bl, -math.pi/2, -math.pi)
    append_segment(x, y, v, sx, sy, bl_corner_speed)

    # West straight: smoothly taper from offset_bl_corner (at cy_bl) back to offset_straight (at y=0),
    # then follow the normal dynamic taper into the TL corner (at cy_tl).
    if abs(offset_bl_corner - offset_corner) > 1e-4:
        y_mid = (cy_bl + cy_tl) / 2.0
        n_taper = max(10, int(round(abs(y_mid - cy_bl) / POINT_SPACING)) + 1)
        ys_taper = np.linspace(cy_bl, y_mid, n_taper)
        progress = np.linspace(0.0, math.pi, n_taper)
        xs_taper = (-30.0 + offset_bl_corner) + (offset_straight - offset_bl_corner) * 0.5 * (1.0 - np.cos(progress))
        append_segment(x, y, v, xs_taper.tolist(), ys_taper.tolist(), straight_speed)
        sx, sy = sample_dynamic_line_y_major(y_mid, cy_tl, cy_bl, cy_tl, -30.0, offset_straight, offset_corner, +1)
        append_segment(x, y, v, sx, sy, straight_speed)
    else:
        sx, sy = sample_dynamic_line_y_major(cy_bl, cy_tl, cy_bl, cy_tl, -30.0, offset_straight, offset_corner, +1)
        append_segment(x, y, v, sx, sy, straight_speed)

    sx, sy = sample_arc((cx_tl, cy_tl), r, math.pi, math.pi/2)
    append_segment(x, y, v, sx, sy, corner_speed)
    sx, sy = sample_dynamic_line_x_major(cx_tl, cx_tr, cx_tl, cx_tr, 15.0, offset_straight, offset_corner, -1)
    append_segment(x, y, v, sx, sy, straight_speed)
    sx, sy = sample_arc((cx_tr, cy_tr), r, math.pi/2, 0)
    append_segment(x, y, v, sx, sy, corner_speed)
    sx, sy = sample_dynamic_line_y_major(cy_tr, cy_br, cy_tr, cy_br, 30.0, offset_straight, offset_corner, -1)
    append_segment(x, y, v, sx, sy, straight_speed)
    sx, sy = sample_arc((cx_br, cy_br), r, 0, -math.pi/2)
    append_segment(x, y, v, sx, sy, corner_speed)
    sx, sy = sample_dynamic_line_x_major(cx_br, end_x, cx_br, cx_bl, -15.0, offset_straight, offset_corner, +1)
    append_segment(x, y, v, sx, sy, straight_speed)

    return x, y, v


def apply_lookahead_braking_profile(px, py, pv, decel=PATH_BRAKING_DECEL):
    """Backward kinematic pass so every speed drop pre-brakes smoothly before the turn."""
    for i in range(len(pv) - 2, -1, -1):
        ds = math.hypot(px[i + 1] - px[i], py[i + 1] - py[i])
        v_allowed = math.sqrt(pv[i + 1] * pv[i + 1] + 2.0 * decel * ds)
        if pv[i] > v_allowed:
            pv[i] = v_allowed

# generate_zamboni_path is the master builder of the resurfacing pattern.
# It calls all the pattern builders in the correct order to generate the entire mission array
def generate_zamboni_path(start_pose_xy=None):
    px, py, pv = [], [], []

    margin_straight = 0.02  # 0.03
    margin_corner = 0.02  # 0.06
    margin_garage_corner = 0.10  # Extra clearance past open garage doorway (keeps front-left bumper/roller inside boards)
    first_offset_straight = CONDITIONER_WIDTH/2 + margin_straight
    first_offset_corner = CONDITIONER_WIDTH/2 + margin_corner
    first_offset_garage_corner = CONDITIONER_WIDTH/2 + margin_garage_corner

    cx_br = 30.0 - CORNER_RADIUS
    cx_bl = -30.0 + CORNER_RADIUS
    cy_tl = 15.0 - CORNER_RADIUS
    cy_bl = -15.0 + CORNER_RADIUS

    lap0_start_x = -15.0
    lap0_end_x = -15.0
    lap0_start_y = -15.0 + first_offset_garage_corner

    if start_pose_xy is not None:
        staging_x, staging_y = float(start_pose_xy[0]), float(start_pose_xy[1])
    else:
        staging_x, staging_y = -10.0, -13.0

    # Ensure at least ~4.5m of westward cosine runway if arrival is further West than -10.5
    if staging_x < lap0_start_x + 1.5:
        lap0_start_x = max(cx_bl, staging_x - 4.5)

    tx0, ty0, tv0 = generate_staging_alignment(
        staging_x=staging_x, staging_y=staging_y, target_x=lap0_start_x, target_y=lap0_start_y
    )
    px.extend(tx0); py.extend(ty0); pv.extend(tv0)

    # Lap 0: Outer board-hugging lap (extra margin & 0.50 m/s through open garage corner)
    lx0, ly0, lv0 = generate_full_wall_lap_bottom(
        offset_straight=first_offset_straight,
        offset_corner=first_offset_corner,
        start_x=lap0_start_x,
        end_x=lap0_end_x,
        straight_speed=OUTER_WALL_STRAIGHT_SPEED,
        corner_speed=OUTER_WALL_CORNER_SPEED,
        bl_corner_speed=GARAGE_CORNER_SPEED,
        entry_speed=GARAGE_CORNER_SPEED,
        offset_bl_corner=first_offset_garage_corner,
    )
    if len(px) > 0 and len(lx0) > 0 and math.hypot(px[-1] - lx0[0], py[-1] - ly0[0]) < 1e-3:
        lx0 = lx0[1:]; ly0 = ly0[1:]; lv0 = lv0[1:]
    px.extend(lx0); py.extend(ly0); pv.extend(lv0)

    lap0_end_y = calculate_dynamic_coord(lap0_end_x, cx_br, cx_bl, -15.0, first_offset_straight, first_offset_corner, +1)
    
    offset_1 = first_offset_straight + LANE_SPACING 
    lap1_start_x = -20.0 
    lap1_start_y = -15.0 + offset_1 

    tx1, ty1 = generate_wall_lane_change_horizontal(
        start_x=lap0_end_x, end_x=lap1_start_x, start_y=lap0_end_y, end_y=lap1_start_y
    )
    append_segment(px, py, pv, tx1, ty1, INNER_WALL_CORNER_SPEED)

    # Lap 1: Inner wall lap (~2 m clear of boards — brisk straights & corners)
    lx1, ly1, lv1 = generate_full_wall_lap_bottom(
        offset_straight=offset_1,
        offset_corner=offset_1,
        start_x=lap1_start_x,
        end_x=lap1_start_x,
        straight_speed=INNER_WALL_STRAIGHT_SPEED,
        corner_speed=INNER_WALL_CORNER_SPEED,
        bl_corner_speed=INNER_WALL_CORNER_SPEED,
        entry_speed=INNER_WALL_CORNER_SPEED,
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
        corner_speed=INNER_WALL_CORNER_SPEED,
    )

    r1 = CORNER_RADIUS - offset_1
    
    sx, sy = sample_dynamic_line_x_major(lap1_start_x, cx_bl, cx_br, cx_bl, -15.0, offset_1, offset_1, +1)
    append_segment(px, py, pv, sx, sy, INNER_WALL_STRAIGHT_SPEED)

    sx, sy = sample_arc((cx_bl, cy_bl), r1, -math.pi/2, -math.pi)
    append_segment(px, py, pv, sx, sy, INNER_WALL_CORNER_SPEED)

    sx, sy = sample_dynamic_line_y_major(cy_bl, lap1_end_y, cy_bl, cy_tl, -30.0, offset_1, offset_1, +1)
    append_segment(px, py, pv, sx, sy, INNER_WALL_STRAIGHT_SPEED)

    px.extend(tx2); py.extend(ty2); pv.extend(tv2)

    sweep_x, sweep_y, sweep_v = generate_classic_zamboni_sweeps(
        x_limit=sweep_x_limit, y_top_start=y_sweep_top_start, y_bottom_start=-10.4, lane_spacing=LANE_SPACING, num_passes=6            
    )
    px.extend(sweep_x); py.extend(sweep_y); pv.extend(sweep_v)

    exit_radius = 5.0
    exit_center_x = px[-1]
    exit_center_y = py[-1] - exit_radius
    
    sx, sy = sample_arc((exit_center_x, exit_center_y), exit_radius, math.pi/2, math.pi)
    append_segment(px, py, pv, sx, sy, EXIT_ARC_SPEED)

    # Whole-path backward lookahead braking pass (smoothly pre-brakes before every corner)
    apply_lookahead_braking_profile(px, py, pv, decel=PATH_BRAKING_DECEL)

    # Extra-gentle deceleration taper into the Phase 2 -> Phase 3A handoff (stop trigger is len - 5)
    stop_idx = max(0, len(px) - 5)
    v_end = 0.12
    exit_decel = 0.20  # gentle m/s^2 on mu=0.15 ice (~2.5m ramp from 1.0 m/s -> 0.12 m/s)
    for i in range(stop_idx, len(pv)):
        pv[i] = min(pv[i], v_end)
    d_rem = 0.0
    for i in range(stop_idx - 1, -1, -1):
        d_rem += math.hypot(px[i + 1] - px[i], py[i + 1] - py[i])
        v_brake = math.sqrt(v_end * v_end + 2.0 * exit_decel * d_rem)
        if v_brake >= pv[i]:
            break
        pv[i] = v_brake

    return px, py, pv

# get_quaternion_from_yaw converts a flat, 2D heading angle into a 3D ROS 2 quaternion (required for Pose messages)
def get_quaternion_from_yaw(yaw):
    q = Quaternion()
    q.x = 0.0
    q.y = 0.0
    q.z = math.sin(yaw / 2.0)
    q.w = math.cos(yaw / 2.0)
    return q

def get_yaw_from_quaternion(q):
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)

def dilate_mask(mask, radius_cells):
    """Separable 2D binary dilation using pure NumPy."""
    if radius_cells <= 0:
        return mask
    padded_x = np.pad(mask, ((0, 0), (radius_cells, radius_cells)), mode='constant', constant_values=False)
    horiz = np.zeros_like(mask)
    for dx in range(2 * radius_cells + 1):
        horiz |= padded_x[:, dx:dx + mask.shape[1]]

    padded_y = np.pad(horiz, ((radius_cells, radius_cells), (0, 0)), mode='constant', constant_values=False)
    vert = np.zeros_like(mask)
    for dy in range(2 * radius_cells + 1):
        vert |= padded_y[dy:dy + mask.shape[0], :]
    return vert

# ============================================================
# MASTER ROS 2 CLIENT NODE (ALL PHASES)
# ============================================================
class ZamboniMasterNode(Node):
    def __init__(self):
        super().__init__('Zamboni_AI')
        
        # --- Action Clients & Publishers ---
        self._nav_to_pose_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.cmd_vel_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        # self._nav_to_pose_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        # self._conditioner_client = ActionClient(self, FollowJointTrajectory, '/conditioner_controller/follow_joint_trajectory')
        self.state_pub = self.create_publisher(String, '/mission_state', 10)
        self.rviz_path_pub = self.create_publisher(Path, '/zamboni_static_path', 10) # Publisher for static trajectory
        self.pile_marker_pub = self.create_publisher(Marker, '/detected_pile_marker', 10)
        self.speed_limit_pub = self.create_publisher(SpeedLimit, '/speed_limit', 10)

        # --- Safety Auto-Resume Parameter ---
        self.declare_parameter('safety_auto_resume_sec', 3.0)
        self.safety_auto_resume_sec = float(self.get_parameter('safety_auto_resume_sec').value)

        # --- Phase 1 Tunable Parameters (Direct Forward-Only Garage-to-Wall Alignment) ---
        self.declare_parameter('phase1_wall_x', -10.0)
        self.declare_parameter('phase1_wall_y', -13.0)
        self.declare_parameter('phase1_wall_yaw', math.pi)

        try:
            from ament_index_python.packages import get_package_share_directory
            nav_share = get_package_share_directory('ice_resurfacer_nav')
            default_forward_bt = os.path.join(nav_share, 'config', 'navigate_to_pose_ackermann_forward.xml')
        except Exception:
            repo_root = os.path.abspath(os.path.join(os.path.dirname(__file__), '..', '..'))
            default_forward_bt = os.path.join(
                repo_root, 'ice_resurfacer_nav', 'config', 'navigate_to_pose_ackermann_forward.xml'
            )
        self.declare_parameter('forward_bt_xml', default_forward_bt)

        # --- Phase 3 Tunable Parameters (Dynamic Snowpile Approach & MPPI Reversing) ---
        self.declare_parameter('staging_x', -41.50)
        self.declare_parameter('staging_y', -17.00)
        self.declare_parameter('staging_yaw', -math.pi / 2.0)

        self.declare_parameter('pit_x_min', -44.00)
        self.declare_parameter('pit_x_max', -38.50)
        self.declare_parameter('pit_y_min', -25.50)
        self.declare_parameter('pit_y_max', -21.00)
        self.declare_parameter('wall_subtraction_margin', 0.18)

        self.declare_parameter('detect_x_min', 2.60)
        self.declare_parameter('detect_y_abs_max', 2.20)
        self.declare_parameter('min_cluster_points', 8)
        self.declare_parameter('min_cluster_width', 0.80)
        self.declare_parameter('max_cluster_width', 4.50)
        self.declare_parameter('min_surface_roughness', 0.02)
        self.declare_parameter('required_confirm_frames', 5)

        self.declare_parameter('bumper_x_offset', 2.55)
        self.declare_parameter('target_standoff', 0.50)
        self.declare_parameter('dock_speed', 0.30)
        self.declare_parameter('fallback_min_y', -25.50)
        self.declare_parameter('unload_duration_sec', 5.0)

        self.declare_parameter('reverse_x', -48.00)
        self.declare_parameter('reverse_y', -14.00)
        self.declare_parameter('reverse_yaw', 0.0)

        self.declare_parameter('garage_x', -36.50)
        self.declare_parameter('garage_y', -10.25)
        self.declare_parameter('garage_yaw', 0.0)

        self.phase1_wall_x = float(self.get_parameter('phase1_wall_x').value)
        self.phase1_wall_y = float(self.get_parameter('phase1_wall_y').value)
        self.phase1_wall_yaw = float(self.get_parameter('phase1_wall_yaw').value)
        self.forward_bt_xml = str(self.get_parameter('forward_bt_xml').value)

        self.staging_x = self.get_parameter('staging_x').value
        self.staging_y = self.get_parameter('staging_y').value
        self.staging_yaw = self.get_parameter('staging_yaw').value

        self.pit_x_min = self.get_parameter('pit_x_min').value
        self.pit_x_max = self.get_parameter('pit_x_max').value
        self.pit_y_min = self.get_parameter('pit_y_min').value
        self.pit_y_max = self.get_parameter('pit_y_max').value
        self.wall_margin = self.get_parameter('wall_subtraction_margin').value

        self.detect_x_min = self.get_parameter('detect_x_min').value
        self.detect_y_abs_max = self.get_parameter('detect_y_abs_max').value
        self.min_cluster_pts = self.get_parameter('min_cluster_points').value
        self.min_cluster_width = self.get_parameter('min_cluster_width').value
        self.max_cluster_width = self.get_parameter('max_cluster_width').value
        self.min_roughness = self.get_parameter('min_surface_roughness').value
        self.req_confirm_frames = self.get_parameter('required_confirm_frames').value

        self.bumper_x = self.get_parameter('bumper_x_offset').value
        self.target_standoff = self.get_parameter('target_standoff').value
        self.dock_speed = self.get_parameter('dock_speed').value
        self.fallback_min_y = self.get_parameter('fallback_min_y').value
        self.unload_duration = self.get_parameter('unload_duration_sec').value

        self.reverse_x = self.get_parameter('reverse_x').value
        self.reverse_y = self.get_parameter('reverse_y').value
        self.reverse_yaw = self.get_parameter('reverse_yaw').value

        self.garage_x = self.get_parameter('garage_x').value
        self.garage_y = self.get_parameter('garage_y').value
        self.garage_yaw = self.get_parameter('garage_yaw').value

        # --- Static Map Storage (for Phase 3B wall subtraction) ---
        self.static_wall_mask = None
        self.map_res = None
        self.map_origin_x = None
        self.map_origin_y = None
        self.map_w = 0
        self.map_h = 0

        # ROS2 Service Server
        self.start_srv = self.create_service(Trigger, '/start_sequence', self.start_callback)
        self.stop_srv = self.create_service(Trigger, '/stop_sequence', self.stop_callback)
        self.reset_srv = self.create_service(Trigger, '/reset_zamboni', self.reset_callback)
        self.pause_srv = self.create_service(Trigger, '/pause_sequence', self.pause_callback)
        self.resume_srv = self.create_service(Trigger, '/resume_sequence', self.resume_callback)

        # --- TF2 Listener ---
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        # Coverage tracker
        self.coverage_pub = self.create_publisher(OccupancyGrid, '/ice_coverage_map', 1)
        self.coverage_percent_pub = self.create_publisher(Float32, '/ice_coverage_percent', 10)

        # Grid parameters: 
        self.grid_res = 0.1
        self.grid_width = 60.0
        self.grid_height = 30.0
        self.grid_w = int(self.grid_width / self.grid_res)
        self.grid_h = int(self.grid_height / self.grid_res)

        # Grid origin
        self.grid_origin_x = -self.grid_width / 2.0
        self.grid_origin_y = -self.grid_height / 2.0

        # Mask (true if cell is inside the rounded rink)
        self.rink_mask = np.zeros((self.grid_h, self.grid_w), dtype=np.bool_)

        # Filling coverage grid with -1 by default
        self.coverage_grid = np.full((self.grid_h, self.grid_w), -1, dtype=np.int8)
        self.total_ice_cells = 0

        # Pre-calculate the exact rounded rink geometry!
        for y in range(self.grid_h):
            for x in range(self.grid_w):
                wx = self.grid_origin_x + x * self.grid_res
                wy = self.grid_origin_y + y * self.grid_res
                
                abs_x = abs(wx)
                abs_y = abs(wy)
                
                # Check if it's within the 60x30 bounding box
                if abs_x <= 30.0 and abs_y <= 15.0:
                    # Check if it's in the straightaways or the corners
                    if abs_x <= (30.0 - CORNER_RADIUS) or abs_y <= (15.0 - CORNER_RADIUS):
                        self.rink_mask[y, x] = True
                    else:
                        # Pythagorean theorem for the rounded corners
                        dist = math.hypot(abs_x - (30.0 - CORNER_RADIUS), abs_y - (15.0 - CORNER_RADIUS))
                        if dist <= CORNER_RADIUS:
                            self.rink_mask[y, x] = True
                
                # If it's valid ice, mark it as 0 (Uncleaned) and count it
                if self.rink_mask[y, x]:
                    self.coverage_grid[y, x] = 0
                    self.total_ice_cells += 1
                    
        self.coverage_update_counter = 0
        
        # We need a variable to track if we are allowed to run
        self.is_running = False
        
        # --- State Tracking ---
        self.mission_state = 'IDLE'
        self.previous_mission_state = None
        self.paused_by_safety = False
        self.auto_resume_timer = None
        self.nav_goal_handle = None
        self.delay_timer = None
        self.current_nav2_speed_limit = 0.0
        self.conditioner_joint_pos = None
        self.current_path_index = 0
        self.current_cmd_v = 0.0
        self.last_odom_vx = 0.0
        self.last_cmd_time = None
        self.path_x = []
        self.path_y = []
        self.path_v = []

        # --- Phase 3B/3C Sub-State Tracking ---
        self.phase3b_unloading = False
        self.phase3c_reversed = False
        self.missed_pile_ticks = 0
        self.confirm_count = 0
        self.last_candidate_map_xy = None
        self.logged_pile_lock = False
        
        self.odom_sub = self.create_subscription(
            Odometry, 
            '/odometry/filtered', 
            self.odom_callback, 
            qos_profile_sensor_data
        )

        map_qos = QoSProfile(
            depth=1,
            durability=QoSDurabilityPolicy.TRANSIENT_LOCAL,
            reliability=QoSReliabilityPolicy.RELIABLE,
        )
        self.map_sub = self.create_subscription(OccupancyGrid, '/map', self.map_callback, map_qos)
        self.scan_sub = self.create_subscription(LaserScan, '/scan', self.scan_callback, 10)
        self.joint_state_sub = self.create_subscription(
            JointState, '/joint_states', self.joint_state_callback, qos_profile_sensor_data
        )

        self.safety_sub = self.create_subscription(
            String,
            '/safety_status',
            self.safety_status_callback,
            10
        )
        self.vision_safety_sub = self.create_subscription(
            String,
            '/vision_safety',
            self.vision_safety_callback,
            10
        )
        self.lidar_safety_status = 'CLEAR'
        self.vision_safety_status = 'CLEAR'
        self.current_safety_status = 'CLEAR'

    # start_callback is the service trigger for UI start sequence command
    def start_callback(self, request, response):
        if self.mission_state != 'IDLE':
            self.get_logger().warn(f"Aloitus estetty. Laitteisto ei ole valmiudessa.")
            response.success = False
            response.message = "Virhe: Jääkone ei ole valmiina" 
            return response

        if self.is_running:
            response.success = False
            response.message = "Jäänajo on jo käynnissä"
            return response

        if self._get_effective_safety_status('PHASE_1A') == 'STOP':
            self.get_logger().warn("Aloitus estetty: Este havaittu edessä!")
            response.success = False
            response.message = "Este edessä. Poista este ennen aloitusta."
            return response
        
        self.is_running = True
        self.paused_by_safety = False
        self._cancel_auto_resume_timer()
        self.get_logger().info("Jäänajo aloitettu ohjauspaneelista")
        
        # Triggering the first phase of sequence
        self.start_phase_1_transit()
        
        response.success = True
        response.message = "Sequence started successfully."
        return response

    # stop_callback is the service trigger for UI stop sequence command
    def stop_callback(self, request, response):
        if not self.is_running:
            response.success = False
            response.message = "Already stopped."
            return response

        self.is_running = False
        self.paused_by_safety = False
        self._cancel_auto_resume_timer()
        self._set_nav2_speed_limit(0.0)
        self.get_logger().warn("Jäänajo keskeytetty")
        self.set_and_publish_state('HALTED')

        # Cancel snow dump timer if active
        if self.delay_timer is not None:
            self.delay_timer.cancel()
            self.delay_timer = None

        # Cancel any active Nav2 goals
        if self.nav_goal_handle is not None:
            self.get_logger().info("Perutaan reitti...")
            self.nav_goal_handle.cancel_goal_async()
            self.nav_goal_handle = None

        # Emergency brake when halting operation
        self.publish_zero_velocity()
        
        response.success = True
        response.message = "Emergency Stop executed."
        return response

    def reset_callback(self, request, response):
        # can be reseted only in halt state
        if self.mission_state != 'HALTED':
            response.success = False
            response.message = "Laitteisto ei ole Hätäseis-tilassa"
            return response

        # get the current position in the map
        try: 
            t = self.tf_buffer.lookup_transform('map', 'base_link', rclpy.time.Time())
            rx = t.transform.translation.x
            ry = t.transform.translation.y
        except Exception as ex:
            self.get_logger().error(f"Sijaintia ei voida varmistaa: {ex}")
            response.success = False
            response.message = "Sijainnin varmistus epäonnistui."
            return response

        # Garage geofence
        GARAGE_X_FRONT = -32.0
        GARAGE_X_BACK  = -38.0
        GARAGE_Y_RIGHT = -12.0
        GARAGE_Y_LEFT  = -8.0

        # Checking whether the robot is within garage geofence
        if GARAGE_X_BACK <= rx <= GARAGE_X_FRONT and GARAGE_Y_RIGHT <= ry <= GARAGE_Y_LEFT:
            self.get_logger().info("Jääkone on turvallisesti tallissa. Viat kuitattu.")

            # Reseting coverage map and Phase 3 sub-states
            self.coverage_reset()
            self.phase3b_unloading = False
            self.phase3c_reversed = False

            self.set_and_publish_state('IDLE')

            response.success = True
            response.message = "Jääkone on nollattu ja valmiudessa"
        else: 
            self.get_logger().warn(f"Kuittaus estetty. Jääkone ei ole tallissa")
            response.success = False
            response.message = "Siirrä jääkone talliin"

        return response

    def pause_callback(self, request, response):
        if self.mission_state in ['IDLE', 'HALTED', 'PAUSED']:
            response.success = False
            response.message = f"Cannot pause from current state: {self.mission_state}"
            return response

        self.previous_mission_state = self.mission_state
        self.paused_by_safety = False
        self._cancel_auto_resume_timer()
        self._set_nav2_speed_limit(0.0)
        self.set_and_publish_state('PAUSED')

        # Cancel snow dump wait timer if paused during Phase 3B unload
        if self.delay_timer is not None:
            self.delay_timer.cancel()
            self.delay_timer = None

        # Cancel active Nav2 dynamic planner goal
        if self.nav_goal_handle is not None:
            self.get_logger().info("Perutaan aktiivinen Nav2-tavoite tauon ajaksi...")
            self.nav_goal_handle.cancel_goal_async()
            self.nav_goal_handle = None

        self.publish_zero_velocity()

        self.get_logger().warn("Sekvenssi pysäytetty")
        response.success = True
        response.message = "Sekvenssi pysäytetty onnistuneesti"
        return response

    def resume_callback(self, request, response):
        if self.mission_state != 'PAUSED':
            response.success = False
            response.message = "Ei voida jatkaa. Sekvenssi ei ole PAUSED-tilassa"
            return response

        # Safety interlock: block resume if an obstacle is still in the STOP zone for the target phase
        if self._get_effective_safety_status(self.previous_mission_state) == 'STOP':
            self.get_logger().warn("Jatkaminen estetty: Este on edelleen edessä!")
            response.success = False
            response.message = "Este edelleen edessä. Poista este ennen jatkamista."
            return response

        self.paused_by_safety = False
        self._cancel_auto_resume_timer()
        restored_state = self._resume_mission()

        self.get_logger().info(f"Sekvenssi palautettu ({restored_state}). Jatketaan jäänajoa.")
        response.success = True
        response.message = "Sekvenssiä jatkettu"
        return response

    def _resume_mission(self):
        restored_state = self.previous_mission_state
        self.previous_mission_state = None

        # Re-dispatch goals / sub-phases cleanly after pause
        nav_phase_handlers = {
            'PHASE_1A': self.start_phase_1_transit,
            'PHASE_3A': self.start_exit_maneuver_3a,
            'PHASE_3D': self.start_exit_maneuver_3d,
        }

        if restored_state in nav_phase_handlers:
            nav_phase_handlers[restored_state]()
        elif restored_state == 'PHASE_3B':
            if self.phase3b_unloading:
                self._begin_snow_unload()
            else:
                self.start_phase_3b_docking()
        elif restored_state == 'PHASE_3C':
            if self.phase3c_reversed:
                self.start_exit_maneuver_3d()
            else:
                self.start_exit_maneuver_3c()
        elif restored_state is not None:
            # PHASE_2 resumes automatically via odom_callback
            self.set_and_publish_state(restored_state)

        return restored_state

    def publish_zero_velocity(self):
        self.current_cmd_v = 0.0
        self.last_cmd_time = None

        stop_msg = Twist()

        # command zero velocity
        stop_msg.linear.x = 0.0
        stop_msg.angular.z = 0.0

        self.cmd_vel_pub.publish(stop_msg)
        self.get_logger().info("Jääkone pysäytetty")

    def joint_state_callback(self, msg):
        try:
            idx = msg.name.index('conditioner_joint')
            if idx < len(msg.position):
                self.conditioner_joint_pos = float(msg.position[idx])
        except ValueError:
            pass

    def _set_nav2_speed_limit(self, limit_mps):
        limit_mps = float(limit_mps)
        if abs(limit_mps - self.current_nav2_speed_limit) < 1e-4:
            return
        msg = SpeedLimit()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.percentage = False
        msg.speed_limit = limit_mps  # 0.0 restores nominal Nav2 speed limit
        self.speed_limit_pub.publish(msg)
        self.current_nav2_speed_limit = limit_mps

    def _cancel_auto_resume_timer(self):
        if self.auto_resume_timer is not None:
            self.auto_resume_timer.cancel()
            self.auto_resume_timer = None

    def _get_effective_safety_status(self, state=None):
        """Return effective safety level for the given mission state.

        During PHASE_3B (slow snowpile docking), only YOLO person detection is enforced
        so the snowpile ahead of the bumper never blocks docking. All other phases
        (including PHASE_3C reversing, where obstacle_detection flips rearward) enforce
        both LiDAR and YOLO.
        """
        if state is None:
            state = self.mission_state
        if state == 'PHASE_3B':
            return self.vision_safety_status

        severity = {'CLEAR': 0, 'CAUTION': 1, 'STOP': 2}
        if severity.get(self.vision_safety_status, 0) > severity.get(self.lidar_safety_status, 0):
            return self.vision_safety_status
        return self.lidar_safety_status

    def _trigger_safety_pause(self, reason_prefix="Este havaittu"):
        if self.mission_state in ['IDLE', 'HALTED', 'PAUSED']:
            return

        paused_from = self.mission_state
        self.get_logger().error(
            f"{reason_prefix} tilassa {paused_from} "
            f"(LiDAR: {self.lidar_safety_status}, YOLO: {self.vision_safety_status}). Automaattinen pysäytys."
        )
        self.previous_mission_state = paused_from
        self.paused_by_safety = True
        self._cancel_auto_resume_timer()
        self._set_nav2_speed_limit(0.0)
        self.set_and_publish_state('PAUSED')

        if self.delay_timer is not None:
            self.delay_timer.cancel()
            self.delay_timer = None

        if self.nav_goal_handle is not None:
            self.get_logger().info("Perutaan aktiivinen Nav2-tavoite turvapysäytyksen ajaksi...")
            self.nav_goal_handle.cancel_goal_async()
            self.nav_goal_handle = None

        self.publish_zero_velocity()

    def _auto_resume_after_clear(self):
        self._cancel_auto_resume_timer()
        if self.mission_state != 'PAUSED' or not self.paused_by_safety:
            return
        if self._get_effective_safety_status(self.previous_mission_state) != 'CLEAR':
            return

        self.paused_by_safety = False
        restored_state = self._resume_mission()
        self.get_logger().info(
            f"Este poistunut ({self.safety_auto_resume_sec:.1f} s vapaa). "
            f"Jatketaan automaattisesti tilasta {restored_state}."
        )

    def safety_status_callback(self, msg):
        self.lidar_safety_status = msg.data
        self._update_combined_safety_status()

    def vision_safety_callback(self, msg):
        self.vision_safety_status = msg.data
        self._update_combined_safety_status()

    def _update_combined_safety_status(self):
        severity = {'CLEAR': 0, 'CAUTION': 1, 'STOP': 2}
        prev_status = self.current_safety_status
        if severity.get(self.vision_safety_status, 0) > severity.get(self.lidar_safety_status, 0):
            combined = self.vision_safety_status
        else:
            combined = self.lidar_safety_status
        self.current_safety_status = combined

        # Handle auto-resume when paused specifically due to a safety STOP
        if self.mission_state == 'PAUSED' and self.paused_by_safety:
            eff_resume = self._get_effective_safety_status(self.previous_mission_state)
            if eff_resume == 'CLEAR' and self.safety_auto_resume_sec > 0.0:
                if self.auto_resume_timer is None:
                    self.get_logger().info(
                        f"Reitti vapaa. Jatketaan automaattisesti {self.safety_auto_resume_sec:.1f} s kuluttua..."
                    )
                    self.auto_resume_timer = self.create_timer(
                        self.safety_auto_resume_sec, self._auto_resume_after_clear
                    )
            else:
                self._cancel_auto_resume_timer()
            return

        if self.mission_state in ['IDLE', 'HALTED', 'PAUSED']:
            return

        eff_status = self._get_effective_safety_status(self.mission_state)

        if eff_status == 'STOP':
            self._trigger_safety_pause("Este havaittu")
        elif eff_status == 'CAUTION':
            if self.mission_state in ['PHASE_1A', 'PHASE_3A', 'PHASE_3C', 'PHASE_3D']:
                limit = 0.30 if self.mission_state == 'PHASE_3C' else CAUTION_SPEED
                if self.current_nav2_speed_limit == 0.0:
                    self.get_logger().warn(
                        f"Este varoitusalueella tilassa {self.mission_state} "
                        f"(LiDAR: {self.lidar_safety_status}, YOLO: {self.vision_safety_status}). "
                        f"Rajoitetaan Nav2-nopeus {limit:.2f} m/s."
                    )
                self._set_nav2_speed_limit(limit)
            elif self.mission_state == 'PHASE_2' and prev_status != 'CAUTION':
                self.get_logger().warn(
                    f"Este varoitusalueella (LiDAR: {self.lidar_safety_status}, YOLO: {self.vision_safety_status}). Hidastetaan."
                )
        else:
            if self.mission_state in ['PHASE_1A', 'PHASE_3A', 'PHASE_3C', 'PHASE_3D']:
                self._set_nav2_speed_limit(0.0)

    def coverage_reset(self):
        # Coverage tracker reset
        self.coverage_grid.fill(-1)
        self.coverage_grid[self.rink_mask] = 0
        pct_msg = Float32()
        pct_msg.data = 0.0
        self.coverage_percent_pub.publish(pct_msg)

        # Broadcast the wiped, clean map back to RViz
        grid_msg = OccupancyGrid()
        grid_msg.header.stamp = self.get_clock().now().to_msg()
        grid_msg.header.frame_id = 'map'
        grid_msg.info.resolution = self.grid_res
        grid_msg.info.width = self.grid_w
        grid_msg.info.height = self.grid_h
        grid_msg.info.origin.position.x = float(self.grid_origin_x)
        grid_msg.info.origin.position.y = float(self.grid_origin_y)
        
        grid_msg.data = self.coverage_grid.flatten().tolist()
        self.coverage_pub.publish(grid_msg)


    # set_and_publish_state updates the robot's current status (e.g., "IDLE" or "RESURFACING") 
    # and broadcasts it to the ROS network so the UI can display it.
    def set_and_publish_state(self, new_state):
        self.mission_state = new_state
        msg = String()
        msg.data = new_state
        self.state_pub.publish(msg)

        # Dictionary of the sequence phases that 
        state_dict = {
            "PHASE_1A": "1A: Ajetaan jäälle",
            "PHASE_1B": "1B: Jäänajon valmistelu",
            "PHASE_2": "2: Jäänajo",
            "PHASE_3A": "3A: Ajetaan pois jäältä",
            "PHASE_3B": "3B: Ajetaan lumentyhjäyspaikalle",
            "PHASE_3C": "3C: Peruutetaan pois lumentyhjäyspaikalta",
            "PHASE_3D": "3D: Ajetaan takaisin talliin",
            "IDLE": "Valmiudessa",
            "HALTED": "Hätäseis",
            "PAUSED": "Tauko"
        }

        state_description = state_dict.get(new_state, new_state)

        self.get_logger().info(f"Nykyinen tila: {state_description} ")

        # Keep Nav2 speed limit synchronized when transitioning between phases
        if new_state in ['PHASE_1A', 'PHASE_3A', 'PHASE_3C', 'PHASE_3D']:
            eff = self._get_effective_safety_status(new_state)
            limit = 0.30 if new_state == 'PHASE_3C' else CAUTION_SPEED
            self._set_nav2_speed_limit(limit if eff == 'CAUTION' else 0.0)
        else:
            self._set_nav2_speed_limit(0.0)

    # ============================================================
    # SHARED ODOMETRY CALLBACK (Custom Driver) 
    # ============================================================

    # During Phase 2, odom_callback acts as the Pure Pursuit controller (overriding Nav2), 
    # mathematically steering the robot along the arrays based on its TF2 map position.
    # It also performs the reverse out of snow pit
    def odom_callback(self, msg):
        self.last_odom_vx = float(msg.twist.twist.linear.x)

        # ----------------------------------------------------
        # PHASE 2: RESURFACING PURE PURSUIT
        # ----------------------------------------------------

        # When operation is halted, static path planning will not go through
        if self.mission_state in ['HALTED', 'PAUSED']:
            return

        # Starting static resurfacing in phase 2
        if self.mission_state == 'PHASE_2':
            # Ask TF2 for the robot position in the MAP frame 
            # This is to ensure that the static plan will be w.r.t to the map frame

            if self._get_effective_safety_status('PHASE_2') == 'STOP':
                self._trigger_safety_pause("Turvalukko")
                return

            try: 
                t = self.tf_buffer.lookup_transform(
                    'map',
                    'base_link',
                    rclpy.time.Time()
                ) 
            except TransformException as ex:
                self.get_logger().warn(f'Could not transform base_link to map: {ex}')
                return

            # using map coordinates
            rx = t.transform.translation.x
            ry = t.transform.translation.y
            q = t.transform.rotation

            siny_cosp = 2 * (q.w * q.z + q.x * q.y)
            cosy_cosp = 1 - 2 * (q.y * q.y + q.z * q.z)
            ryaw = math.atan2(siny_cosp, cosy_cosp)

            # ----------------
            # Coverage tracker (oriented rectangular conditioner footprint, gated on blade down)
            # ----------------
            blade_down = (
                self.conditioner_joint_pos is None
                or self.conditioner_joint_pos >= CONDITIONER_DOWN_THRESHOLD
            )
            if blade_down:
                cos_y = math.cos(ryaw)
                sin_y = math.sin(ryaw)

                # Conditioner center sits 1.09 m behind rear axle (URDF conditioner_joint origin)
                cond_x = rx + CONDITIONER_OFFSET_X * cos_y
                cond_y = ry + CONDITIONER_OFFSET_X * sin_y

                half_l = CONDITIONER_LENGTH / 2.0
                half_w = CONDITIONER_WIDTH / 2.0
                bound_cells = int(math.ceil(math.hypot(half_l, half_w) / self.grid_res))

                cx = int(round((cond_x - self.grid_origin_x) / self.grid_res))
                cy = int(round((cond_y - self.grid_origin_y) / self.grid_res))

                y_min = max(0, cy - bound_cells)
                y_max = min(self.grid_h, cy + bound_cells + 1)
                x_min = max(0, cx - bound_cells)
                x_max = min(self.grid_w, cx + bound_cells + 1)

                if x_min < x_max and y_min < y_max:
                    xs = self.grid_origin_x + np.arange(x_min, x_max, dtype=np.float64) * self.grid_res
                    ys = self.grid_origin_y + np.arange(y_min, y_max, dtype=np.float64) * self.grid_res
                    dx = xs[np.newaxis, :] - cond_x
                    dy = ys[:, np.newaxis] - cond_y

                    # Project subgrid offsets into conditioner local frame
                    local_x = dx * cos_y + dy * sin_y
                    local_y = -dx * sin_y + dy * cos_y

                    rect_mask = (
                        (np.abs(local_x) <= half_l)
                        & (np.abs(local_y) <= half_w)
                        & self.rink_mask[y_min:y_max, x_min:x_max]
                    )
                    self.coverage_grid[y_min:y_max, x_min:x_max][rect_mask] = 100

            # Throttle the publisher so we only send the map to RViz at ~5 Hz
            self.coverage_update_counter += 1
            if self.coverage_update_counter % 10 == 0:
                # Calculating completion percentage
                cleaned_cells = np.count_nonzero(self.coverage_grid == 100)
                completion_pct = (cleaned_cells / self.total_ice_cells) * 100.0 if self.total_ice_cells > 0 else 0.0

                # Publish the percentage
                pct_msg = Float32()
                pct_msg.data = float(completion_pct)
                self.coverage_percent_pub.publish(pct_msg)

                # Publish the map
                grid_msg = OccupancyGrid()
                grid_msg.header.stamp = self.get_clock().now().to_msg()
                grid_msg.header.frame_id = 'map'
                grid_msg.info.resolution = self.grid_res
                grid_msg.info.width = self.grid_w
                grid_msg.info.height = self.grid_h
                grid_msg.info.origin.position.x = float(self.grid_origin_x)
                grid_msg.info.origin.position.y = float(self.grid_origin_y)
                
                # Flatten the 2D array back into a 1D list for ROS
                grid_msg.data = self.coverage_grid.flatten().tolist()
                self.coverage_pub.publish(grid_msg)

            # The path array will only show 30 next points to not get confused about 
            # crossing paths
            search_window = 30 # 100 # 30 = 3 meters, 100 = 10 meters
            start_idx = self.current_path_index
            end_idx = min(start_idx + search_window, len(self.path_x))
            
            dx_arr = self.path_x[start_idx:end_idx] - rx
            dy_arr = self.path_y[start_idx:end_idx] - ry
            distances = dx_arr**2 + dy_arr**2
            local_closest = np.argmin(distances)
            
            self.current_path_index = start_idx + local_closest

            # When the Phase 2 is completed, we move to Phase 3A 
            # by calling the start_exit_maneuver_3a function
            if self.current_path_index >= len(self.path_x) - 5:
                self.publish_zero_velocity()
                # self.set_conditioner_position(-0.2) 
                self.get_logger().info('Jäänajo valmis. Ajetaan pois jäältä')
                self.start_exit_maneuver_3a()
                return

            # lookahead_dist = 3.5 # 2.5  # Static lookahead distance

            # Dynamic lookahead distance NOT IN USE
            # actual_v = msg.twist.twist.linear.x # forward velocity from EKF
            lookahead_dist = max(1.6, min(2.6, self.current_cmd_v * 1.4))

            lookahead_idx = self.current_path_index
            
            while lookahead_idx < len(self.path_x) - 1:
                dist = math.hypot(self.path_x[lookahead_idx] - rx, self.path_y[lookahead_idx] - ry)
                if dist >= lookahead_dist:
                    break
                lookahead_idx += 1

            target_x = self.path_x[lookahead_idx]
            target_y = self.path_y[lookahead_idx]
            desired_v = self.path_v[self.current_path_index]

            # Pre-brake when an obstacle enters the CAUTION zone
            if self.current_safety_status == 'CAUTION':
                desired_v = min(desired_v, CAUTION_SPEED)

            # Linear acceleration / deceleration ramp (uses ROS sim clock)
            now = self.get_clock().now()
            if self.last_cmd_time is None:
                dt = 0.0
            else:
                dt = (now - self.last_cmd_time).nanoseconds / 1e9
                if dt < 0.0 or dt > 0.5:
                    dt = 0.0
            self.last_cmd_time = now

            if desired_v > self.current_cmd_v:
                self.current_cmd_v = min(desired_v, self.current_cmd_v + MAX_LINEAR_ACCEL * dt)
            elif desired_v < self.current_cmd_v:
                self.current_cmd_v = max(desired_v, self.current_cmd_v - MAX_LINEAR_DECEL * dt)

            alpha = math.atan2(target_y - ry, target_x - rx) - ryaw
            alpha = math.atan2(math.sin(alpha), math.cos(alpha)) 

            
            curvature = (2.0 * math.sin(alpha)) / lookahead_dist
            angular_velocity = self.current_cmd_v * curvature

            # Dynamic curvature calculation NOT IN USE
            # Calculating steering with actual velocity
            # calc_v = max(0.1, actual_v)
            # angular_velocity = calc_v * curvature

            twist = Twist()
            twist.linear.x = float(self.current_cmd_v)
            twist.angular.z = float(angular_velocity)
            self.cmd_vel_pub.publish(twist)
            return


    # ============================================================
    # PHASE 1A: DIRECT FORWARD-ONLY GARAGE EXIT TO BOTTOM WALL
    # ============================================================
    def start_phase_1_transit(self):
        self.get_logger().info(
            f'Vaihe 1A: Ajetaan tallista suoraan laidan aloituspisteeseen '
            f'({self.phase1_wall_x:.2f}, {self.phase1_wall_y:.2f})'
        )
        self._nav_to_pose_client.wait_for_server()

        self.set_and_publish_state('PHASE_1A')

        goal_msg = NavigateToPose.Goal()
        goal_msg.behavior_tree = self.forward_bt_xml
        goal_msg.pose.header.frame_id = 'map'
        goal_msg.pose.header.stamp = self.get_clock().now().to_msg()
        goal_msg.pose.pose.position.x = float(self.phase1_wall_x)
        goal_msg.pose.pose.position.y = float(self.phase1_wall_y)
        goal_msg.pose.pose.orientation = get_quaternion_from_yaw(self.phase1_wall_yaw)

        send_goal_future = self._nav_to_pose_client.send_goal_async(goal_msg)
        send_goal_future.add_done_callback(self._transit_1a_goal_response_callback)

    def _transit_1a_goal_response_callback(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().error('Phase 1A Goal Rejected!')
            self.is_running = False
            self.set_and_publish_state('IDLE')
            return

        if self.mission_state in ['PAUSED', 'HALTED']:
            goal_handle.cancel_goal_async()
            return

        self.nav_goal_handle = goal_handle

        get_result_future = goal_handle.get_result_async()
        get_result_future.add_done_callback(self._transit_1a_result_callback)

    def _transit_1a_result_callback(self, future):
        self.nav_goal_handle = None
        if self.mission_state in ['PAUSED', 'HALTED']:
            return

        result = future.result()
        if result.status == GoalStatus.STATUS_SUCCEEDED:
            pose = self._get_map_pose()
            if pose is not None:
                rx, ry, ryaw = pose
                dyaw = math.atan2(math.sin(self.phase1_wall_yaw - ryaw), math.cos(self.phase1_wall_yaw - ryaw))
                self.get_logger().info(
                    f'Vaihe 1A valmis ({rx:.2f}, {ry:.2f}, yaw={math.degrees(ryaw):.1f} deg | '
                    f'err dx={self.phase1_wall_x - rx:+.2f} m, dy={self.phase1_wall_y - ry:+.2f} m, '
                    f'dyaw={math.degrees(dyaw):+.1f} deg). Siirrytään jäänajoon...'
                )
            else:
                self.get_logger().info('Vaihe 1A valmis. Siirrytään jäänajoon...')
            self.start_phase_2_resurfacing()
        else:
            self.get_logger().error(f'Vaihe 1A epäonnistui (status: {result.status})')
            self.publish_zero_velocity()
            self.is_running = False
            self.set_and_publish_state('IDLE')

    # ============================================================
    # PHASE 2: INITIATING RIGID RESURFACING
    # ============================================================
    def start_phase_2_resurfacing(self):
        self.get_logger().info('Vaihe 2: Jäänajo aloitettu...')
        pose = self._get_map_pose()
        start_pose_xy = (pose[0], pose[1]) if pose is not None else (self.phase1_wall_x, self.phase1_wall_y)
        px, py, pv = generate_zamboni_path(start_pose_xy=start_pose_xy)

        # Rviz path visualization
        path_msg = Path()
        path_msg.header.frame_id = 'map'
        path_msg.header.stamp = self.get_clock().now().to_msg()

        # Loop through the arrays and build the PoseStamped messages
        for i in range(len(px) - 1):
            pose = PoseStamped()
            pose.header = path_msg.header
            pose.pose.position.x = float(px[i])
            pose.pose.position.y = float(py[i])
            pose.pose.position.z = 0.0

            # calculating the yaw for Rviz arrows
            dy = py[i+1] - py[i]
            dx = px[i+1] - px[i]
            yaw = math.atan2(dy, dx)
            pose.pose.orientation = get_quaternion_from_yaw(yaw)

            path_msg.poses.append(pose)

        # append the very last point
        if len(px) > 0:
            final_pose = PoseStamped()
            final_pose.header = path_msg.header
            final_pose.pose.position.x = float(px[-1])
            final_pose.pose.position.y = float(py[-1])
            final_pose.pose.orientation = path_msg.poses[-1].pose.orientation if len(path_msg.poses) > 0 else get_quaternion_from_yaw(0.0)
            path_msg.poses.append(final_pose)

        # publish to Rviz
        self.rviz_path_pub.publish(path_msg)

        # self.set_conditioner_position(0.2)
        self.path_x = np.array(px)
        self.path_y = np.array(py)
        self.path_v = np.array(pv)
        self.current_path_index = 0
        # Seed Pure Pursuit speed from live forward velocity so MPPI -> Phase 2 has no braking jerk
        self.current_cmd_v = max(0.0, min(STAGING_SPEED, self.last_odom_vx))
        self.last_cmd_time = self.get_clock().now()
        
        # This unlocks the odom_callback's Phase 2 block!
        self.set_and_publish_state('PHASE_2')

    # ============================================================
    # PHASE 3 HELPERS: STATIC MAP SUBTRACTION & SNOWPILE DETECTION
    # ============================================================
    def map_callback(self, msg):
        self.map_res = float(msg.info.resolution)
        self.map_w = int(msg.info.width)
        self.map_h = int(msg.info.height)
        self.map_origin_x = float(msg.info.origin.position.x)
        self.map_origin_y = float(msg.info.origin.position.y)

        grid = np.asarray(msg.data, dtype=np.int8).reshape((self.map_h, self.map_w))
        occ_mask = grid >= 65
        radius_cells = int(math.ceil(self.wall_margin / self.map_res))
        self.static_wall_mask = dilate_mask(occ_mask, radius_cells)
        self.get_logger().info(
            f"Loaded static map ({self.map_w}x{self.map_h} @ {self.map_res:.3f} m) "
            f"with {self.wall_margin:.2f} m wall subtraction mask."
        )

    def _get_map_pose(self):
        try:
            t = self.tf_buffer.lookup_transform('map', 'base_link', rclpy.time.Time())
            rx = t.transform.translation.x
            ry = t.transform.translation.y
            ryaw = get_yaw_from_quaternion(t.transform.rotation)
            return rx, ry, ryaw
        except TransformException:
            return None

    def _publish_pile_marker(self, front_x, center_y):
        marker = Marker()
        marker.header.frame_id = 'base_link'
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.ns = 'pile_detection'
        marker.id = 0
        marker.type = Marker.SPHERE
        marker.action = Marker.ADD
        marker.pose.position.x = float(front_x)
        marker.pose.position.y = float(center_y)
        marker.pose.position.z = 0.45
        marker.pose.orientation.w = 1.0
        marker.scale.x = 0.40
        marker.scale.y = 0.40
        marker.scale.z = 0.40
        marker.color.r = 0.0
        marker.color.g = 1.0
        marker.color.b = 0.2
        marker.color.a = 0.9
        self.pile_marker_pub.publish(marker)

    def _is_valid_snowpile(self, cluster_pts):
        if len(cluster_pts) < self.min_cluster_pts:
            return False, 0.0, 0.0

        span = float(np.hypot(np.ptp(cluster_pts[:, 0]), np.ptp(cluster_pts[:, 1])))
        if not (self.min_cluster_width <= span <= self.max_cluster_width):
            return False, span, 0.0

        # Mean perpendicular distance from best-fit line (rejects flat pit walls)
        centered = cluster_pts - np.mean(cluster_pts, axis=0)
        _, _, vh = np.linalg.svd(centered, full_matrices=False)
        normal = vh[-1]
        roughness = float(np.mean(np.abs(centered @ normal)))

        if roughness < self.min_roughness:
            return False, span, roughness

        return True, span, roughness

    # ============================================================
    # PHASE 3A: DIRECT APPROACH TO SNOW PIT STAGING POSE
    # ============================================================
    def start_exit_maneuver_3a(self):
        self.get_logger().info(
            f"Vaihe 3A: Ajetaan suoraan lumentyhjäyspaikan lähestymispisteeseen ({self.staging_x:.2f}, {self.staging_y:.2f})"
        )
        self.phase3b_unloading = False
        self.phase3c_reversed = False
        self.set_and_publish_state('PHASE_3A')

        goal_msg = NavigateToPose.Goal()
        goal_msg.behavior_tree = self.forward_bt_xml
        goal_msg.pose.header.frame_id = 'map'
        goal_msg.pose.header.stamp = self.get_clock().now().to_msg()
        goal_msg.pose.pose.position.x = float(self.staging_x)
        goal_msg.pose.pose.position.y = float(self.staging_y)
        goal_msg.pose.pose.orientation = get_quaternion_from_yaw(self.staging_yaw)

        send_goal_future = self._nav_to_pose_client.send_goal_async(goal_msg)
        send_goal_future.add_done_callback(self._exit_goal_3a_response_callback)

    def _exit_goal_3a_response_callback(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().error('Phase 3A staging goal rejected by Nav2!')
            return

        if self.mission_state in ['PAUSED', 'HALTED']:
            goal_handle.cancel_goal_async()
            return

        self.nav_goal_handle = goal_handle
        get_result_future = goal_handle.get_result_async()
        get_result_future.add_done_callback(self._exit_result_3a_callback)

    def _exit_result_3a_callback(self, future):
        self.nav_goal_handle = None
        if self.mission_state in ['PAUSED', 'HALTED']:
            return

        result = future.result()
        if result.status == GoalStatus.STATUS_SUCCEEDED:
            pose = self._get_map_pose()
            if pose:
                self.get_logger().info(
                    f"Vaihe 3A valmis ({pose[0]:.2f}, {pose[1]:.2f}, yaw={pose[2]:.2f}). "
                    "Aloitetaan dynaaminen lumikasan tunnistus..."
                )
            self.start_phase_3b_docking()
        else:
            self.get_logger().error(f"Vaihe 3A epäonnistui (status: {result.status})")

    # ============================================================
    # PHASE 3B: DYNAMIC SNOWPILE DETECTION, DOCKING & UNLOADING
    # ============================================================
    def start_phase_3b_docking(self):
        self.phase3b_unloading = False
        self.missed_pile_ticks = 0
        self.confirm_count = 0
        self.last_candidate_map_xy = None
        self.logged_pile_lock = False
        self.set_and_publish_state('PHASE_3B')

    def scan_callback(self, msg):
        if self.mission_state != 'PHASE_3B' or self.phase3b_unloading:
            return

        pose = self._get_map_pose()
        if pose is None:
            return
        rx, ry, ryaw = pose

        # Hard fallback Y limit
        if ry <= self.fallback_min_y:
            self.publish_zero_velocity()
            self.get_logger().warn(f"Saavutettu vararaja (Y={ry:.2f} m) — tyhjennetään tähän.")
            self._begin_snow_unload()
            return

        ranges = np.asarray(msg.ranges, dtype=np.float32)
        angles = msg.angle_min + np.arange(len(ranges), dtype=np.float32) * msg.angle_increment
        valid = np.isfinite(ranges) & (ranges >= msg.range_min) & (ranges <= msg.range_max)
        ranges = ranges[valid]
        angles = angles[valid]

        if ranges.size == 0:
            return

        x_base = ranges * np.cos(angles)
        y_base = ranges * np.sin(angles)

        cos_y = math.cos(ryaw)
        sin_y = math.sin(ryaw)
        x_map = x_base * cos_y - y_base * sin_y + rx
        y_map = x_base * sin_y + y_base * cos_y + ry

        # 1. Filter to snow-pit ROI and ahead of front bumper
        roi_mask = (
            (x_map >= self.pit_x_min)
            & (x_map <= self.pit_x_max)
            & (y_map >= self.pit_y_min)
            & (y_map <= self.pit_y_max)
            & (x_base >= self.detect_x_min)
            & (np.abs(y_base) <= self.detect_y_abs_max)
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

        if xb_roi.size < self.min_cluster_pts:
            self.confirm_count = 0
            self.missed_pile_ticks += 1
            if self.missed_pile_ticks > 45:
                self.publish_zero_velocity()
                self.get_logger().warn("Lumikasaa ei havaittu ROI-alueella — tyhjennetään lähestymispisteessä.")
                self._begin_snow_unload()
            return

        # 3. Cluster remaining novel points left-to-right
        order = np.argsort(yb_roi)
        pts = np.column_stack((xb_roi[order], yb_roi[order]))
        diffs = np.hypot(np.diff(pts[:, 0]), np.diff(pts[:, 1]))
        split_indices = np.where(diffs > 0.35)[0] + 1
        clusters = np.split(pts, split_indices)

        valid_piles = []
        for c in clusters:
            ok, span, rough = self._is_valid_snowpile(c)
            if ok:
                valid_piles.append((c, span, rough))

        if not valid_piles:
            self.confirm_count = 0
            self.missed_pile_ticks += 1
            if self.missed_pile_ticks > 45:
                self.publish_zero_velocity()
                self.get_logger().warn("Havaitut pisteet eivät täyttäneet lumikasan kriteerejä — tyhjennetään.")
                self._begin_snow_unload()
            return

        self.missed_pile_ticks = 0

        # Select closest pile weighted slightly toward centerline
        best_cluster, span, rough = min(
            valid_piles,
            key=lambda item: float(np.min(item[0][:, 0])) + 1.2 * abs(float(np.mean(item[0][:, 1]))),
        )
        front_x = float(np.min(best_cluster[:, 0]))
        center_y = float(np.mean(best_cluster[:, 1]))
        clearance = front_x - self.bumper_x

        # 4. Temporal persistence check in map coordinates
        cand_map_x = front_x * cos_y - center_y * sin_y + rx
        cand_map_y = front_x * sin_y + center_y * cos_y + ry
        if (
            self.last_candidate_map_xy is not None
            and math.hypot(cand_map_x - self.last_candidate_map_xy[0], cand_map_y - self.last_candidate_map_xy[1]) < 0.25
        ):
            self.confirm_count += 1
        else:
            self.confirm_count = 1
        self.last_candidate_map_xy = (cand_map_x, cand_map_y)

        if self.confirm_count < self.req_confirm_frames:
            return

        self._publish_pile_marker(front_x, center_y)

        if not self.logged_pile_lock:
            self.logged_pile_lock = True
            self.get_logger().info(
                f"Lumikasa tunnistettu (leveys={span:.2f} m, karkeus={rough:.3f} m, pts={len(best_cluster)}) "
                f"base_link ({front_x:.2f}, {center_y:+.2f}), etäisyys={clearance:.2f} m"
            )

        if clearance <= self.target_standoff:
            self.publish_zero_velocity()
            self.get_logger().info(
                f"Vaihe 3B valmis (etäisyys {clearance:.2f} m, sivupoikkeama {center_y:+.2f} m). Tyhjennetään lumisäiliötä..."
            )
            self._begin_snow_unload()
            return

        # Creep forward with gentle proportional steering toward the pile's center
        bearing = math.atan2(center_y, front_x)
        twist = Twist()
        twist.linear.x = float(self.dock_speed)
        twist.angular.z = float(max(-0.15, min(0.15, 0.8 * bearing)))
        self.cmd_vel_pub.publish(twist)

    def _begin_snow_unload(self):
        self.phase3b_unloading = True
        if self.mission_state != 'PHASE_3B':
            self.set_and_publish_state('PHASE_3B')
        self.publish_zero_velocity()
        if self.delay_timer is not None:
            self.delay_timer.cancel()
        self.delay_timer = self.create_timer(self.unload_duration, self._finish_snow_unload)

    def _finish_snow_unload(self):
        if self.delay_timer is not None:
            self.delay_timer.cancel()
            self.delay_timer = None
        if self.mission_state in ['PAUSED', 'HALTED']:
            return

        self.phase3b_unloading = False
        self.get_logger().info('Lumisäiliö tyhjennetty. Peruutetaan pois lumikasalta...')
        self.start_exit_maneuver_3c()

    # ============================================================
    # PHASE 3C: NAV2/MPPI REVERSE OUT OF SNOW PIT
    # ============================================================
    def start_exit_maneuver_3c(self):
        self.get_logger().info(
            f"Vaihe 3C: Peruutetaan pois lumikasalta pisteeseen ({self.reverse_x:.2f}, {self.reverse_y:.2f})"
        )
        self.phase3c_reversed = False
        self.set_and_publish_state('PHASE_3C')

        goal_msg = NavigateToPose.Goal()
        goal_msg.pose.header.frame_id = 'map'
        goal_msg.pose.header.stamp = self.get_clock().now().to_msg()
        goal_msg.pose.pose.position.x = float(self.reverse_x)
        goal_msg.pose.pose.position.y = float(self.reverse_y)
        goal_msg.pose.pose.orientation = get_quaternion_from_yaw(self.reverse_yaw)

        send_goal_future = self._nav_to_pose_client.send_goal_async(goal_msg)
        send_goal_future.add_done_callback(self._exit_goal_3c_response_callback)

    def _exit_goal_3c_response_callback(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().error('Phase 3C reverse goal rejected by Nav2!')
            return

        if self.mission_state in ['PAUSED', 'HALTED']:
            goal_handle.cancel_goal_async()
            return

        self.nav_goal_handle = goal_handle
        get_result_future = goal_handle.get_result_async()
        get_result_future.add_done_callback(self._exit_result_3c_callback)

    def _exit_result_3c_callback(self, future):
        self.nav_goal_handle = None
        if self.mission_state in ['PAUSED', 'HALTED']:
            return

        result = future.result()
        if result.status == GoalStatus.STATUS_SUCCEEDED:
            self.phase3c_reversed = True
            self.publish_zero_velocity()
            self.get_logger().info('Peruutettu pois lumikasalta. Pysähdytään hetkeksi ennen talliin ajoa...')
            if self.delay_timer is not None:
                self.delay_timer.cancel()
            self.delay_timer = self.create_timer(1.0, self._start_garage_park_after_stop)
        else:
            self.get_logger().error(f"Vaihe 3C epäonnistui (status: {result.status})")

    def _start_garage_park_after_stop(self):
        if self.delay_timer is not None:
            self.delay_timer.cancel()
            self.delay_timer = None
        if self.mission_state in ['PAUSED', 'HALTED']:
            return
        self.start_exit_maneuver_3d()

    # ============================================================
    # PHASE 3D: FINAL PARK IN GARAGE
    # ============================================================
    def start_exit_maneuver_3d(self):
        self.get_logger().info('Vaihe 3D: Ajetaan takaisin talliin')
        self.set_and_publish_state('PHASE_3D')

        goal_msg = NavigateToPose.Goal()
        goal_msg.behavior_tree = self.forward_bt_xml
        goal_msg.pose.header.frame_id = 'map'
        goal_msg.pose.header.stamp = self.get_clock().now().to_msg()
        goal_msg.pose.pose.position.x = float(self.garage_x)
        goal_msg.pose.pose.position.y = float(self.garage_y)
        goal_msg.pose.pose.orientation = get_quaternion_from_yaw(self.garage_yaw)

        send_goal_future = self._nav_to_pose_client.send_goal_async(goal_msg)
        send_goal_future.add_done_callback(self._exit_goal_3d_response_callback)

    def _exit_goal_3d_response_callback(self, future):
        goal_handle = future.result()
        if not goal_handle.accepted:
            self.get_logger().error('Parking goal rejected by Nav2!')
            return

        if self.mission_state in ['PAUSED', 'HALTED']:
            goal_handle.cancel_goal_async()
            return

        self.nav_goal_handle = goal_handle
        get_result_future = goal_handle.get_result_async()
        get_result_future.add_done_callback(self._exit_result_3d_callback)

    def _exit_result_3d_callback(self, future):
        self.nav_goal_handle = None
        if self.mission_state in ['PAUSED', 'HALTED']:
            return

        result = future.result()
        if result.status == GoalStatus.STATUS_SUCCEEDED:
            self.publish_zero_velocity()
            self.phase3b_unloading = False
            self.phase3c_reversed = False
            self.set_and_publish_state('IDLE')
            self.is_running = False
            self.get_logger().info('Vaihe 3D valmis. Jää on ajettu ja jääkone tallissa')

            # Coverage tracker reset
            self.coverage_reset()

def main(args=None):
    rclpy.init(args=args)
    client = ZamboniMasterNode()
    
    # Kick off Phase 1 immediately
    #def run_once():
    #    client.init_timer.cancel()
    #    client.start_phase_1_transit()

    #client.init_timer = client.create_timer(5.0, run_once)
    
    rclpy.spin(client)
    client.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()