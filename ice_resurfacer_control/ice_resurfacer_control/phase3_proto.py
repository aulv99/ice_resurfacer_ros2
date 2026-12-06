#!/usr/bin/env python3

import math
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import Quaternion, Twist
from nav2_msgs.action import NavigateToPose
from nav_msgs.msg import OccupancyGrid
from sensor_msgs.msg import LaserScan
from std_msgs.msg import String
from visualization_msgs.msg import Marker
from tf2_ros import Buffer, TransformListener, TransformException


def yaw_from_quat(q):
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


def quat_from_yaw(yaw):
    q = Quaternion()
    q.x = 0.0
    q.y = 0.0
    q.z = math.sin(yaw / 2.0)
    q.w = math.cos(yaw / 2.0)
    return q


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


class Phase3PrototypeNode(Node):
    def __init__(self):
        super().__init__('phase3_prototype')

        # --- Tunable Parameters ---
        # Staging pose in front of the snow pit, facing South (-pi/2)
        self.declare_parameter('staging_x', -41.50)
        self.declare_parameter('staging_y', -17.00)
        self.declare_parameter('staging_yaw', -math.pi / 2.0)

        # Refined snow pit ROI in map coordinates
        self.declare_parameter('pit_x_min', -44.00)
        self.declare_parameter('pit_x_max', -38.50)
        self.declare_parameter('pit_y_min', -25.50)
        self.declare_parameter('pit_y_max', -21.00)

        # Static map wall subtraction margin (m)
        self.declare_parameter('wall_subtraction_margin', 0.18)

        # Snowpile geometric & temporal verification
        self.declare_parameter('detect_x_min', 2.60)
        self.declare_parameter('detect_y_abs_max', 2.20)
        self.declare_parameter('min_cluster_points', 8)
        self.declare_parameter('min_cluster_width', 0.80)
        self.declare_parameter('max_cluster_width', 4.50)
        self.declare_parameter('min_surface_roughness', 0.02)
        self.declare_parameter('required_confirm_frames', 5)

        # Terminal docking & safety limits
        self.declare_parameter('bumper_x_offset', 2.55)       # Front bumper X in base_link
        self.declare_parameter('target_standoff', 0.5)       # Desired gap from bumper to pile (m)
        self.declare_parameter('dock_speed', 0.30)            # Creep speed during docking (m/s)
        self.declare_parameter('fallback_min_y', -25.50)      # Hard Y stop if no pile is seen
        self.declare_parameter('unload_duration_sec', 5.0)

        # Final garage parking pose
        self.declare_parameter('garage_x', -36.50)
        self.declare_parameter('garage_y', -10.25)
        self.declare_parameter('garage_yaw', 0.0)

        # REVERSE pose (far enough West for a single forward S-curve into the garage)
        self.declare_parameter('reverse_x', -48.00)
        self.declare_parameter('reverse_y', -14.00)
        self.declare_parameter('reverse_yaw', 0.0)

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

        self.garage_x = self.get_parameter('garage_x').value
        self.garage_y = self.get_parameter('garage_y').value
        self.garage_yaw = self.get_parameter('garage_yaw').value

        self.reverse_x = self.get_parameter('reverse_x').value
        self.reverse_y = self.get_parameter('reverse_y').value
        self.reverse_yaw = self.get_parameter('reverse_yaw').value        

        # --- Static Map Storage ---
        self.static_wall_mask = None
        self.map_res = None
        self.map_origin_x = None
        self.map_origin_y = None
        self.map_w = 0
        self.map_h = 0

        # --- ROS Interfaces ---
        self._nav_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.cmd_vel_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.state_pub = self.create_publisher(String, '/mission_state', 10)
        self.marker_pub = self.create_publisher(Marker, '/detected_pile_marker', 10)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        map_qos = QoSProfile(
            depth=1,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            reliability=ReliabilityPolicy.RELIABLE,
        )
        self.map_sub = self.create_subscription(OccupancyGrid, '/map', self.map_callback, map_qos)
        self.scan_sub = self.create_subscription(LaserScan, '/scan', self.scan_callback, 10)

        self.state = 'INIT'
        self.nav_goal_handle = None
        self.unload_timer = None
        self.park_delay_timer = None
        self.missed_pile_ticks = 0
        self.confirm_count = 0
        self.last_candidate_map_xy = None
        self.logged_lock = False

        self.startup_timer = self.create_timer(0.5, self._start_once)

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

    def _set_state(self, new_state):
        self.state = new_state
        msg = String()
        msg.data = new_state
        self.state_pub.publish(msg)
        self.get_logger().info(f"[Phase3 Prototype] State -> {new_state}")

    def _get_map_pose(self):
        try:
            t = self.tf_buffer.lookup_transform('map', 'base_link', rclpy.time.Time())
            rx = t.transform.translation.x
            ry = t.transform.translation.y
            ryaw = yaw_from_quat(t.transform.rotation)
            return rx, ry, ryaw
        except TransformException:
            return None

    def _stop_robot(self):
        self.cmd_vel_pub.publish(Twist())

    def _publish_target_marker(self, front_x, center_y):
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
        self.marker_pub.publish(marker)

    def _start_once(self):
        self.startup_timer.cancel()
        self.get_logger().info("Waiting for navigate_to_pose action server...")
        self._nav_client.wait_for_server()
        self.start_direct_approach()

    # ============================================================
    # STEP 1: DIRECT APPROACH TO SNOW PIT STAGING POSE
    # ============================================================
    def start_direct_approach(self):
        self._set_state('PHASE_3A_DIRECT')
        self.get_logger().info(
            f"Navigating directly to snow pit staging ({self.staging_x:.2f}, {self.staging_y:.2f})"
        )

        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = float(self.staging_x)
        goal.pose.pose.position.y = float(self.staging_y)
        goal.pose.pose.orientation = quat_from_yaw(self.staging_yaw)

        future = self._nav_client.send_goal_async(goal)
        future.add_done_callback(self._approach_goal_response)

    def _approach_goal_response(self, future):
        handle = future.result()
        if not handle.accepted:
            self.get_logger().error("Direct approach goal rejected by Nav2!")
            return
        self.nav_goal_handle = handle
        handle.get_result_async().add_done_callback(self._approach_result)

    def _approach_result(self, future):
        self.nav_goal_handle = None
        result = future.result()
        if result.status == GoalStatus.STATUS_SUCCEEDED:
            pose = self._get_map_pose()
            if pose:
                self.get_logger().info(
                    f"Reached staging at map ({pose[0]:.2f}, {pose[1]:.2f}, yaw={pose[2]:.2f}). "
                    "Scanning snow-pit ROI with static-map subtraction..."
                )
            self.missed_pile_ticks = 0
            self.confirm_count = 0
            self.last_candidate_map_xy = None
            self.logged_lock = False
            self._set_state('PHASE_3B_DOCK')
        else:
            self.get_logger().error(f"Approach failed with status: {result.status}")

    # ============================================================
    # STEP 2: STATIC-MAP SUBTRACTED SNOWPILE DETECTION & DOCKING
    # ============================================================
    def _is_valid_snowpile(self, cluster_pts):
        if len(cluster_pts) < self.min_cluster_pts:
            return False, 0.0, 0.0

        span = float(np.hypot(np.ptp(cluster_pts[:, 0]), np.ptp(cluster_pts[:, 1])))
        if not (self.min_cluster_width <= span <= self.max_cluster_width):
            return False, span, 0.0

        # Compute mean perpendicular distance from best-fit line (rejects flat walls)
        centered = cluster_pts - np.mean(cluster_pts, axis=0)
        _, _, vh = np.linalg.svd(centered, full_matrices=False)
        normal = vh[-1]
        roughness = float(np.mean(np.abs(centered @ normal)))

        if roughness < self.min_roughness:
            return False, span, roughness

        return True, span, roughness

    def scan_callback(self, msg):
        if self.state != 'PHASE_3B_DOCK':
            return

        pose = self._get_map_pose()
        if pose is None:
            return
        rx, ry, ryaw = pose

        # Hard fallback Y limit
        if ry <= self.fallback_min_y:
            self._stop_robot()
            self.get_logger().warn(
                f"Reached fallback Y limit ({ry:.2f} m) — unloading here."
            )
            self._begin_unload()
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

        # 1. Filter to snow-pit ROI and ahead of the front bumper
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
                self._stop_robot()
                self.get_logger().warn("No novel snowpile points in ROI — unloading at staging.")
                self._begin_unload()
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
                self._stop_robot()
                self.get_logger().warn(
                    "Detected points did not meet snowpile footprint/roughness criteria — unloading."
                )
                self._begin_unload()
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

        self._publish_target_marker(front_x, center_y)

        if not self.logged_lock:
            self.logged_lock = True
            self.get_logger().info(
                f"Snowpile verified (width={span:.2f} m, roughness={rough:.3f} m, pts={len(best_cluster)}) "
                f"at base_link ({front_x:.2f}, {center_y:+.2f}), clearance={clearance:.2f} m"
            )

        if clearance <= self.target_standoff:
            self._stop_robot()
            self.get_logger().info(
                f"Docked at clearance {clearance:.2f} m (lateral offset {center_y:+.2f} m). Unloading..."
            )
            self._begin_unload()
            return

        # Creep forward with gentle proportional steering toward the pile's center
        bearing = math.atan2(center_y, front_x)
        twist = Twist()
        twist.linear.x = float(self.dock_speed)
        twist.angular.z = float(max(-0.15, min(0.15, 0.8 * bearing)))
        self.cmd_vel_pub.publish(twist)

    # ============================================================
    # STEP 3: UNLOAD WAIT -> STEP 4: DIRECT DRIVE TO GARAGE
    # ============================================================
    def _begin_unload(self):
        self._set_state('PHASE_3B_UNLOAD')
        self._stop_robot()
        self.unload_timer = self.create_timer(self.unload_duration, self._finish_unload)

    def _finish_unload(self):
        if self.unload_timer is not None:
            self.unload_timer.cancel()
            self.unload_timer = None
        self.get_logger().info("Snow unloaded. Driving directly to garage...")
        self.start_garage_reverse()

    def start_garage_reverse(self):
        self._set_state('PHASE_3C')
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = float(self.reverse_x)
        goal.pose.pose.position.y = float(self.reverse_y)
        goal.pose.pose.orientation = quat_from_yaw(self.reverse_yaw)

        future = self._nav_client.send_goal_async(goal)
        future.add_done_callback(self._reverse_goal_response)


    def _reverse_goal_response(self, future):
        handle = future.result()
        if not handle.accepted:
            self.get_logger().error("reverse park goal rejected by Nav2!")
            return
        self.nav_goal_handle = handle
        handle.get_result_async().add_done_callback(self._reverse_result)

    def _reverse_result(self, future):
        self.nav_goal_handle = None
        result = future.result()
        if result.status == GoalStatus.STATUS_SUCCEEDED:
            self._stop_robot()
            self.get_logger().info("Reversed out of the pile. Stopping briefly before driving to garage...")
            self.park_delay_timer = self.create_timer(1.0, self._start_garage_park_after_stop)

    def _start_garage_park_after_stop(self):
        if self.park_delay_timer is not None:
            self.park_delay_timer.cancel()
            self.park_delay_timer = None
        self.start_garage_park()

    def start_garage_park(self):
        self._set_state('PHASE_3D')
        goal = NavigateToPose.Goal()
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = float(self.garage_x)
        goal.pose.pose.position.y = float(self.garage_y)
        goal.pose.pose.orientation = quat_from_yaw(self.garage_yaw)

        future = self._nav_client.send_goal_async(goal)
        future.add_done_callback(self._park_goal_response)

    def _park_goal_response(self, future):
        handle = future.result()
        if not handle.accepted:
            self.get_logger().error("Garage park goal rejected by Nav2!")
            return
        self.nav_goal_handle = handle
        handle.get_result_async().add_done_callback(self._park_result)

    def _park_result(self, future):
        self.nav_goal_handle = None
        result = future.result()
        if result.status == GoalStatus.STATUS_SUCCEEDED:
            self._stop_robot()
            self._set_state('IDLE')
            self.get_logger().info("Phase 3 prototype complete — parked in garage.")


def main(args=None):
    rclpy.init(args=args)
    node = Phase3PrototypeNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        node._stop_robot()
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()