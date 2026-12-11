#!/usr/bin/env python3

import math
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy, qos_profile_sensor_data
from geometry_msgs.msg import Point
from nav_msgs.msg import OccupancyGrid, Odometry
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from visualization_msgs.msg import Marker
import tf2_ros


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


class ObstacleDetection(Node):
    def __init__(self):
        super().__init__('obstacle_detection')

        # --- Tunable Safety & Filtering Parameters ---
        self.declare_parameter('corridor_half_width', 1.08)       # Protects full 2.13 m conditioner width
        self.declare_parameter('front_bumper_x', 2.65)            # Just ahead of 2.62 m front bumper/roller
        self.declare_parameter('rear_bumper_x', 1.65)             # Just behind 1.60 m rear conditioner/LiDAR
        self.declare_parameter('min_stop_distance', 1.5)          # Stop distance at low/corner speeds (m)
        self.declare_parameter('max_stop_distance', 3.0)          # Stop distance at top sweep speed (m)
        self.declare_parameter('caution_extra_distance', 2.0)     # Additional caution margin beyond stop (m)
        self.declare_parameter('min_turn_radius', 3.5)            # Physical Ackermann minimum radius (m)
        self.declare_parameter('wall_subtraction_margin', 0.45)   # Static wall dilation radius (absorbs ~3 deg AMCL yaw lag)
        self.declare_parameter('min_obstacle_points', 3)          # Ignore isolated 1-2 ray speckles
        self.declare_parameter('confirm_frames', 2)               # Consecutive frames to escalate alert
        self.declare_parameter('clear_frames', 3)                 # Consecutive clear frames to de-escalate

        # Snow-pit dump ROI excluded from LiDAR static-map novelty (snow pile belongs here; YOLO still guards humans)
        self.declare_parameter('pit_x_min', -44.00)
        self.declare_parameter('pit_x_max', -38.50)
        self.declare_parameter('pit_y_min', -25.50)
        self.declare_parameter('pit_y_max', -21.00)

        self.half_width = float(self.get_parameter('corridor_half_width').value)
        self.front_bumper = float(self.get_parameter('front_bumper_x').value)
        self.rear_bumper = float(self.get_parameter('rear_bumper_x').value)
        self.min_stop_dist = float(self.get_parameter('min_stop_distance').value)
        self.max_stop_dist = float(self.get_parameter('max_stop_distance').value)
        self.caution_extra = float(self.get_parameter('caution_extra_distance').value)
        self.min_turn_radius = float(self.get_parameter('min_turn_radius').value)
        self.wall_margin = float(self.get_parameter('wall_subtraction_margin').value)
        self.min_obstacle_pts = int(self.get_parameter('min_obstacle_points').value)
        self.confirm_frames = int(self.get_parameter('confirm_frames').value)
        self.clear_frames = int(self.get_parameter('clear_frames').value)

        self.pit_x_min = float(self.get_parameter('pit_x_min').value)
        self.pit_x_max = float(self.get_parameter('pit_x_max').value)
        self.pit_y_min = float(self.get_parameter('pit_y_min').value)
        self.pit_y_max = float(self.get_parameter('pit_y_max').value)

        # --- Static Map Storage ---
        self.static_ignore_mask = None
        self.map_res = None
        self.map_origin_x = None
        self.map_origin_y = None
        self.map_w = 0
        self.map_h = 0
        self._warned_no_map = False

        # --- Live Vehicle Motion & Mission State (for forward/reverse curved corridor) ---
        self.current_vx = 0.0
        self.current_wz = 0.0
        self.mission_state = 'IDLE'
        self.last_active_state = 'IDLE'

        # --- TF2 Setup ---
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        # --- Subscribers & Publishers ---
        map_qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self.map_sub = self.create_subscription(OccupancyGrid, '/map', self.map_callback, map_qos)
        self.odom_sub = self.create_subscription(
            Odometry, '/odometry/filtered', self.odom_callback, qos_profile_sensor_data
        )
        self.state_sub = self.create_subscription(String, '/mission_state', self.mission_state_callback, 10)
        self.scan_sub = self.create_subscription(LaserScan, '/scan', self.scan_callback, 10)
        self.safety_pub = self.create_publisher(String, '/safety_status', 10)
        self.corridor_pub = self.create_publisher(Marker, '/safety_corridor_marker', 10)

        # --- Alert & Debounce State ---
        self.current_alert_level = 'CLEAR'
        self.stop_streak = 0
        self.caution_streak = 0
        self.clear_streak = 0

        self.get_logger().info(
            f"Obstacle Monitor Active (curved Ackermann corridor + static-map subtraction "
            f"margin={self.wall_margin:.2f} m, stop={self.min_stop_dist:.1f}..{self.max_stop_dist:.1f} m, "
            f"min_pts={self.min_obstacle_pts})."
        )

    def odom_callback(self, msg):
        self.current_vx = float(msg.twist.twist.linear.x)
        self.current_wz = float(msg.twist.twist.angular.z)

    def mission_state_callback(self, msg):
        self.mission_state = msg.data
        if msg.data != 'PAUSED':
            self.last_active_state = msg.data

    def map_callback(self, msg):
        self.map_res = float(msg.info.resolution)
        self.map_w = int(msg.info.width)
        self.map_h = int(msg.info.height)
        self.map_origin_x = float(msg.info.origin.position.x)
        self.map_origin_y = float(msg.info.origin.position.y)

        grid = np.asarray(msg.data, dtype=np.int8).reshape((self.map_h, self.map_w))
        occ_mask = grid >= 65
        unknown_mask = grid < 0
        radius_cells = int(math.ceil(self.wall_margin / self.map_res))

        # Ignore dilated static walls/boards/doorframes plus unmapped space behind walls
        self.static_ignore_mask = dilate_mask(occ_mask, radius_cells) | unknown_mask
        self._warned_no_map = False
        self.get_logger().info(
            f"Loaded static map ({self.map_w}x{self.map_h} @ {self.map_res:.3f} m) "
            f"with {self.wall_margin:.2f} m ({radius_cells} cells) wall subtraction mask."
        )

    @staticmethod
    def get_yaw_from_quaternion(q):
        siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
        cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
        return math.atan2(siny_cosp, cosy_cosp)

    def apply_transform(self, x_array, y_array, transform):
        yaw = self.get_yaw_from_quaternion(transform.transform.rotation)
        tx = transform.transform.translation.x
        ty = transform.transform.translation.y
        cos_y = math.cos(yaw)
        sin_y = math.sin(yaw)

        x_trans = x_array * cos_y - y_array * sin_y + tx
        y_trans = x_array * sin_y + y_array * cos_y + ty
        return x_trans, y_trans

    def _compute_corridor_params(self):
        """Return (dir_sign, bumper_offset, signed_turn_radius_or_None, stop_dist, caution_dist)."""
        is_reversing = (
            self.current_vx < -0.05
            or self.mission_state == 'PHASE_3C'
            or (self.mission_state == 'PAUSED' and self.last_active_state == 'PHASE_3C')
        )
        dir_sign = -1.0 if is_reversing else 1.0
        bumper_offset = self.rear_bumper if is_reversing else self.front_bumper

        speed = abs(self.current_vx)
        stop_dist = max(self.min_stop_dist, min(self.max_stop_dist, 1.2 + 0.8 * speed))
        caution_dist = stop_dist + self.caution_extra

        # Use curved Ackermann corridor when moving (forward or reverse) and turning appreciably.
        # ICR y-coordinate is R = vx / wz in both directions.
        turn_radius = None
        if speed >= 0.15 and abs(self.current_wz) > 1e-3:
            curvature = self.current_wz / self.current_vx
            if abs(curvature) >= 0.015:  # |R| <= ~66 m
                raw_r = 1.0 / curvature
                if abs(raw_r) < self.min_turn_radius:
                    raw_r = math.copysign(self.min_turn_radius, raw_r)
                turn_radius = raw_r

        return dir_sign, bumper_offset, turn_radius, stop_dist, caution_dist

    def _publish_corridor_marker(self, dir_sign, bumper_offset, turn_radius, stop_dist):
        """Publish RViz outline of the live forward/reverse curved/straight stop corridor in base_link."""
        if self.corridor_pub.get_subscription_count() == 0:
            return

        marker = Marker()
        marker.header.frame_id = 'base_link'
        marker.header.stamp = self.get_clock().now().to_msg()
        marker.ns = 'safety_corridor'
        marker.id = 0
        marker.type = Marker.LINE_STRIP
        marker.action = Marker.ADD
        marker.scale.x = 0.06
        marker.pose.orientation.w = 1.0

        if self.current_alert_level == 'STOP':
            marker.color.r, marker.color.g, marker.color.b, marker.color.a = 1.0, 0.1, 0.1, 0.9
        elif self.current_alert_level == 'CAUTION':
            marker.color.r, marker.color.g, marker.color.b, marker.color.a = 1.0, 0.75, 0.0, 0.9
        else:
            marker.color.r, marker.color.g, marker.color.b, marker.color.a = 0.1, 0.9, 0.3, 0.7

        s_start = bumper_offset
        s_end = bumper_offset + stop_dist
        s_vals = np.linspace(s_start, s_end, 12)

        def to_xy(s_arr, lat_offset):
            if turn_radius is None:
                return dir_sign * s_arr, np.full_like(s_arr, lat_offset)
            r_abs = abs(turn_radius)
            sign_r = 1.0 if turn_radius > 0 else -1.0
            thetas = s_arr / r_abs
            r_edge = r_abs - sign_r * lat_offset
            xs = dir_sign * r_edge * np.sin(thetas)
            ys = turn_radius - sign_r * r_edge * np.cos(thetas)
            return xs, ys

        lx, ly = to_xy(s_vals, +self.half_width)
        rx, ry = to_xy(s_vals[::-1], -self.half_width)
        xs = np.concatenate([lx, rx, [lx[0]]])
        ys = np.concatenate([ly, ry, [ly[0]]])

        marker.points = [Point(x=float(x), y=float(y), z=0.20) for x, y in zip(xs, ys)]
        self.corridor_pub.publish(marker)

    def publish_status(self, status, detail=None):
        if self.current_alert_level != status:
            self.current_alert_level = status
            msg = String()
            msg.data = status
            self.safety_pub.publish(msg)
            suffix = f" ({detail})" if detail else ""
            if status == 'STOP':
                self.get_logger().error(f"Safety Status: STOP{suffix}")
            elif status == 'CAUTION':
                self.get_logger().warn(f"Safety Status: CAUTION{suffix}")
            else:
                self.get_logger().info("Safety Status: CLEAR")

    def scan_callback(self, msg):
        if self.static_ignore_mask is None:
            if not self._warned_no_map:
                self._warned_no_map = True
                self.get_logger().info("Waiting for /map to build static wall subtraction mask...")
            return

        try:
            trans_base = self.tf_buffer.lookup_transform(
                'base_link', msg.header.frame_id, rclpy.time.Time()
            )
            trans_map = self.tf_buffer.lookup_transform(
                'map', msg.header.frame_id, rclpy.time.Time()
            )
        except tf2_ros.TransformException:
            return

        ranges = np.asarray(msg.ranges, dtype=np.float32)
        angles = msg.angle_min + np.arange(len(ranges), dtype=np.float32) * msg.angle_increment

        valid_mask = np.isfinite(ranges) & (ranges >= msg.range_min) & (ranges <= msg.range_max)
        ranges = ranges[valid_mask]
        angles = angles[valid_mask]

        if ranges.size == 0:
            return

        x_laser = ranges * np.cos(angles)
        y_laser = ranges * np.sin(angles)

        # Transform scan points into base_link (for curved/straight swept corridor)
        x_base, y_base = self.apply_transform(x_laser, y_laser, trans_base)

        dir_sign, bumper_offset, turn_radius, stop_dist, caution_dist = self._compute_corridor_params()
        stop_s = bumper_offset + stop_dist
        caution_s = bumper_offset + caution_dist
        dir_label = "REV" if dir_sign < 0.0 else "FWD"

        x_dir = dir_sign * x_base
        if turn_radius is None:
            arc_s = x_dir
            lat_err = np.abs(y_base)
        else:
            r_abs = abs(turn_radius)
            sign_r = 1.0 if turn_radius > 0.0 else -1.0
            theta = np.arctan2(x_dir, r_abs - sign_r * y_base)
            arc_s = r_abs * theta
            lat_err = np.abs(np.hypot(x_base, y_base - turn_radius) - r_abs)

        # Pre-filter to active (forward or reverse) caution corridor before map lookup
        corridor_mask = (
            (lat_err < self.half_width)
            & (arc_s > bumper_offset)
            & (arc_s <= caution_s)
        )

        raw_status = 'CLEAR'
        detail = None

        if np.any(corridor_mask):
            arc_s_c = arc_s[corridor_mask]
            x_map_c, y_map_c = self.apply_transform(x_laser[corridor_mask], y_laser[corridor_mask], trans_map)

            gx = np.floor((x_map_c - self.map_origin_x) / self.map_res).astype(np.int32)
            gy = np.floor((y_map_c - self.map_origin_y) / self.map_res).astype(np.int32)
            in_bounds = (gx >= 0) & (gx < self.map_w) & (gy >= 0) & (gy < self.map_h)

            novel_mask = np.zeros(arc_s_c.shape, dtype=bool)
            novel_mask[in_bounds] = ~self.static_ignore_mask[gy[in_bounds], gx[in_bounds]]

            # Exclude the snow-pit dump zone so the snow pile itself never triggers a false LiDAR STOP
            in_snow_pit = (
                (x_map_c >= self.pit_x_min)
                & (x_map_c <= self.pit_x_max)
                & (y_map_c >= self.pit_y_min)
                & (y_map_c <= self.pit_y_max)
            )
            novel_mask &= ~in_snow_pit

            if np.any(novel_mask):
                arc_s_novel = arc_s_c[novel_mask]
                x_map_novel = x_map_c[novel_mask]
                y_map_novel = y_map_c[novel_mask]

                stop_hits = arc_s_novel <= stop_s
                stop_count = int(np.count_nonzero(stop_hits))
                total_count = int(arc_s_novel.size)

                if stop_count >= self.min_obstacle_pts:
                    raw_status = 'STOP'
                    closest_idx = int(np.argmin(arc_s_novel[stop_hits]))
                    clearance = float(arc_s_novel[stop_hits][closest_idx] - bumper_offset)
                    mx = float(x_map_novel[stop_hits][closest_idx])
                    my = float(y_map_novel[stop_hits][closest_idx])
                    r_str = f"R={turn_radius:+.1f}m" if turn_radius is not None else "straight"
                    detail = f"{dir_label}, pts={stop_count}, dist={clearance:.2f}m, {r_str}, map=({mx:.2f}, {my:.2f})"
                elif total_count >= self.min_obstacle_pts:
                    raw_status = 'CAUTION'
                    closest_idx = int(np.argmin(arc_s_novel))
                    clearance = float(arc_s_novel[closest_idx] - bumper_offset)
                    mx = float(x_map_novel[closest_idx])
                    my = float(y_map_novel[closest_idx])
                    r_str = f"R={turn_radius:+.1f}m" if turn_radius is not None else "straight"
                    detail = f"{dir_label}, pts={total_count}, dist={clearance:.2f}m, {r_str}, map=({mx:.2f}, {my:.2f})"

        # Debounce transitions so transient noise never chatters /safety_status
        if raw_status == 'STOP':
            self.stop_streak += 1
            self.caution_streak += 1
            self.clear_streak = 0
            if self.stop_streak >= self.confirm_frames:
                self.publish_status('STOP', detail)
            elif self.current_alert_level == 'CLEAR' and self.caution_streak >= self.confirm_frames:
                self.publish_status('CAUTION', detail)
        elif raw_status == 'CAUTION':
            self.stop_streak = 0
            self.caution_streak += 1
            self.clear_streak = 0
            if self.current_alert_level == 'CLEAR' and self.caution_streak >= self.confirm_frames:
                self.publish_status('CAUTION', detail)
            elif self.current_alert_level == 'STOP' and self.caution_streak >= self.clear_frames:
                self.publish_status('CAUTION', detail)
        else:
            self.stop_streak = 0
            self.caution_streak = 0
            self.clear_streak += 1
            if self.clear_streak >= self.clear_frames:
                self.publish_status('CLEAR')

        self._publish_corridor_marker(dir_sign, bumper_offset, turn_radius, stop_dist)


def main(args=None):
    rclpy.init(args=args)
    node = ObstacleDetection()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
