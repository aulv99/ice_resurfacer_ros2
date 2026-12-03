#!/usr/bin/env python3

import math
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import Quaternion, Twist
from nav2_msgs.action import NavigateToPose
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


class Phase3PrototypeNode(Node):
    def __init__(self):
        super().__init__('phase3_prototype')

        # --- Tunable Parameters ---
        # Staging pose in front of the snow pit, facing South (-pi/2)
        self.declare_parameter('staging_x', -40.50)
        self.declare_parameter('staging_y', -17.00)
        self.declare_parameter('staging_yaw', -math.pi / 2.0)

        # Snow pit ROI in map coordinates for pile clustering
        self.declare_parameter('pit_x_min', -43.50)
        self.declare_parameter('pit_x_max', -38.00)
        self.declare_parameter('pit_y_min', -25.80)
        self.declare_parameter('pit_y_max', -20.00)

        # Terminal docking & safety limits
        self.declare_parameter('bumper_x_offset', 2.55)       # Front bumper X in base_link
        self.declare_parameter('target_standoff', 0.45)       # Desired gap from bumper to pile (m)
        self.declare_parameter('dock_speed', 0.30)            # Creep speed during docking (m/s)
        self.declare_parameter('fallback_min_y', -25.50)      # Hard Y stop if no pile is seen
        self.declare_parameter('unload_duration_sec', 5.0)

        # Final garage parking pose
        self.declare_parameter('garage_x', -36.50)
        self.declare_parameter('garage_y', -10.25)
        self.declare_parameter('garage_yaw', 0.0)

        # Forward corridor & cluster size bounds (accepts irregular piles up to 3.2 m wide)
        self.declare_parameter('detect_x_min', 2.60)
        self.declare_parameter('detect_y_abs_max', 1.60)
        self.declare_parameter('min_cluster_points', 3)
        self.declare_parameter('min_cluster_width', 0.15)
        self.declare_parameter('max_cluster_width', 3.20)

        self.staging_x = self.get_parameter('staging_x').value
        self.staging_y = self.get_parameter('staging_y').value
        self.staging_yaw = self.get_parameter('staging_yaw').value

        self.pit_x_min = self.get_parameter('pit_x_min').value
        self.pit_x_max = self.get_parameter('pit_x_max').value
        self.pit_y_min = self.get_parameter('pit_y_min').value
        self.pit_y_max = self.get_parameter('pit_y_max').value

        self.bumper_x = self.get_parameter('bumper_x_offset').value
        self.target_standoff = self.get_parameter('target_standoff').value
        self.dock_speed = self.get_parameter('dock_speed').value
        self.fallback_min_y = self.get_parameter('fallback_min_y').value
        self.unload_duration = self.get_parameter('unload_duration_sec').value

        self.garage_x = self.get_parameter('garage_x').value
        self.garage_y = self.get_parameter('garage_y').value
        self.garage_yaw = self.get_parameter('garage_yaw').value

        self.detect_x_min = self.get_parameter('detect_x_min').value
        self.detect_y_abs_max = self.get_parameter('detect_y_abs_max').value
        self.min_cluster_pts = self.get_parameter('min_cluster_points').value
        self.min_cluster_width = self.get_parameter('min_cluster_width').value
        self.max_cluster_width = self.get_parameter('max_cluster_width').value

        # --- ROS Interfaces ---
        self._nav_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.cmd_vel_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.state_pub = self.create_publisher(String, '/mission_state', 10)
        self.marker_pub = self.create_publisher(Marker, '/detected_pile_marker', 10)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.scan_sub = self.create_subscription(LaserScan, '/scan', self.scan_callback, 10)

        self.state = 'INIT'
        self.nav_goal_handle = None
        self.unload_timer = None
        self.missed_pile_ticks = 0
        self.logged_lock = False

        self.startup_timer = self.create_timer(0.5, self._start_once)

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
        marker.scale.x = 0.35
        marker.scale.y = 0.35
        marker.scale.z = 0.35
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
                    f"Reached staging at map ({pose[0]:.2f}, {pose[1]:.2f}, yaw={pose[2]:.2f}). Scanning snow-pit ROI..."
                )
            self.missed_pile_ticks = 0
            self.logged_lock = False
            self._set_state('PHASE_3B_DOCK')
        else:
            self.get_logger().error(f"Approach failed with status: {result.status}")

    # ============================================================
    # STEP 2: SNOW-PIT ROI PILE DETECTION & TERMINAL DOCKING
    # ============================================================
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

        # Filter points inside the map-frame snow-pit ROI and ahead of the front bumper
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

        if xb_roi.size < self.min_cluster_pts:
            self.missed_pile_ticks += 1
            if self.missed_pile_ticks > 45:
                self._stop_robot()
                self.get_logger().warn("No snow pile detected in ROI — unloading at staging.")
                self._begin_unload()
            return

        # Sort points left-to-right by lateral coordinate before clustering
        order = np.argsort(yb_roi)
        pts = np.column_stack((xb_roi[order], yb_roi[order]))

        diffs = np.hypot(np.diff(pts[:, 0]), np.diff(pts[:, 1]))
        split_indices = np.where(diffs > 0.35)[0] + 1
        clusters = np.split(pts, split_indices)

        # Keep clusters within valid pile dimensions (reject isolated single-point noise)
        valid_clusters = []
        for c in clusters:
            if len(c) < self.min_cluster_pts:
                continue
            span = float(np.hypot(np.ptp(c[:, 0]), np.ptp(c[:, 1])))
            if self.min_cluster_width <= span <= self.max_cluster_width:
                valid_clusters.append(c)

        if not valid_clusters:
            self.missed_pile_ticks += 1
            if self.missed_pile_ticks > 45:
                self._stop_robot()
                self.get_logger().warn("No valid pile cluster in snow-pit ROI — unloading.")
                self._begin_unload()
            return

        self.missed_pile_ticks = 0

        # Prefer clusters that are both close and near the centerline
        best_cluster = min(
            valid_clusters,
            key=lambda c: float(np.min(c[:, 0])) + 1.5 * abs(float(np.mean(c[:, 1]))),
        )
        front_x = float(np.min(best_cluster[:, 0]))
        center_y = float(np.mean(best_cluster[:, 1]))
        clearance = front_x - self.bumper_x

        self._publish_target_marker(front_x, center_y)

        if not self.logged_lock:
            self.logged_lock = True
            self.get_logger().info(
                f"Snow pile detected at base_link ({front_x:.2f}, {center_y:+.2f}), clearance={clearance:.2f} m"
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