#!/usr/bin/env python3

import math
import os
from datetime import datetime

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np

import rclpy
from rclpy.node import Node
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry, Path
from std_msgs.msg import String
import tf2_ros


class PoseEvaluatorNode(Node):
    def __init__(self):
        super().__init__('position_error')

        self.declare_parameter('gt_topic', '/ground_truth_pose')
        self.declare_parameter('gt_msg_type', 'auto')  # 'auto', 'Odometry', or 'PoseStamped'
        self.declare_parameter('output_dir', os.path.expanduser('~/ros2_ws/plots'))

        self.gt_topic = self.get_parameter('gt_topic').get_parameter_value().string_value
        self.gt_msg_type = self.get_parameter('gt_msg_type').get_parameter_value().string_value
        self.output_dir = self.get_parameter('output_dir').get_parameter_value().string_value
        os.makedirs(self.output_dir, exist_ok=True)

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        self.latest_gt_pose = None
        self.gt_sub = None
        self.recording = False
        self.current_state = 'IDLE'
        self.start_time = None
        self.saved = False

        # Reference Phase 2 path for cross-track error evaluation
        self.ref_x = None
        self.ref_y = None
        self.track_idx = 0

        self._reset_buffers()

        self.state_sub = self.create_subscription(String, '/mission_state', self.state_callback, 10)
        self.path_sub = self.create_subscription(Path, '/zamboni_static_path', self.path_callback, 10)
        self.timer = self.create_timer(0.1, self.sample_callback)  # 10 Hz sampling
        self.sub_check_timer = self.create_timer(1.0, self._ensure_gt_subscription)

        self.get_logger().info(
            f"Pose & Path-Tracking Evaluator ready (waiting for PHASE_1A | GT: {self.gt_topic} -> {self.output_dir})"
        )

    def _reset_buffers(self):
        self.times = []
        self.gt_x, self.gt_y = [], []
        self.est_x, self.est_y = [], []
        self.pos_errors = []

        # Phase 2 cross-track error buffers
        self.p2_times = []
        self.p2_gt_x, self.p2_gt_y = [], []
        self.p2_cte_est = []         # Controller tracking error (AMCL vs planned path), signed (m)
        self.p2_cte_gt = []          # End-to-end physical error (Ground Truth vs planned path), signed (m)
        self.track_idx = 0

        self.start_time = None
        self.saved = False

    def path_callback(self, msg):
        if len(msg.poses) < 2:
            return
        self.ref_x = np.array([p.pose.position.x for p in msg.poses], dtype=np.float64)
        self.ref_y = np.array([p.pose.position.y for p in msg.poses], dtype=np.float64)
        self.track_idx = 0
        self.get_logger().info(f"Received Phase 2 reference path ({len(self.ref_x)} points) for tracking evaluation.")

    def _ensure_gt_subscription(self):
        if self.gt_sub is not None:
            return

        msg_type = self.gt_msg_type
        if msg_type == 'auto':
            for topic_name, types in self.get_topic_names_and_types():
                if topic_name == self.gt_topic and types:
                    if 'geometry_msgs/msg/PoseStamped' in types:
                        msg_type = 'PoseStamped'
                    elif 'nav_msgs/msg/Odometry' in types:
                        msg_type = 'Odometry'
                    break

        if msg_type == 'PoseStamped':
            self.gt_sub = self.create_subscription(
                PoseStamped, self.gt_topic, self.gt_pose_stamped_callback, 10
            )
            self.get_logger().info(f"Subscribed to {self.gt_topic} [PoseStamped]")
        elif msg_type == 'Odometry':
            self.gt_sub = self.create_subscription(
                Odometry, self.gt_topic, self.gt_odom_callback, 10
            )
            self.get_logger().info(f"Subscribed to {self.gt_topic} [Odometry]")

    def gt_odom_callback(self, msg):
        self.latest_gt_pose = msg.pose.pose

    def gt_pose_stamped_callback(self, msg):
        self.latest_gt_pose = msg.pose

    def state_callback(self, msg):
        state = msg.data.strip()
        self.current_state = state

        if state == 'PHASE_1A' and not self.recording:
            self._reset_buffers()
            self.recording = True
            self.get_logger().info("Aloitetaan paikannus- ja reittiseurannan arviointi...")

        elif state in ('IDLE', 'STANDBY', 'DONE', 'COMPLETED') and self.recording:
            self.recording = False
            self.get_logger().info("Tallennetaan paikannus- ja reittiseurantalokit...")
            self.save_plot()

    @staticmethod
    def _signed_segment_cte(px, py, x1, y1, x2, y2):
        """Signed perpendicular distance from (px, py) to segment (x1,y1)->(x2,y2).
        Positive = left of path travel direction, negative = right of path."""
        vx, vy = x2 - x1, y2 - y1
        seg_len_sq = vx * vx + vy * vy
        if seg_len_sq < 1e-12:
            return math.hypot(px - x1, py - y1)
        wx, wy = px - x1, py - y1
        proj = max(0.0, min(1.0, (wx * vx + wy * vy) / seg_len_sq))
        cx = x1 + proj * vx
        cy = y1 + proj * vy
        dist = math.hypot(px - cx, py - cy)
        cross = vx * (py - cy) - vy * (px - cx)
        return dist if cross >= 0.0 else -dist

    def _evaluate_phase2_cte(self, t, ex, ey, gx, gy):
        if self.ref_x is None or len(self.ref_x) < 2:
            return

        n = len(self.ref_x)
        win_start = max(0, self.track_idx - 5)
        win_end = min(n, self.track_idx + 50)

        dx = self.ref_x[win_start:win_end] - ex
        dy = self.ref_y[win_start:win_end] - ey
        local_idx = int(np.argmin(dx * dx + dy * dy))
        matched_idx = win_start + local_idx
        self.track_idx = max(self.track_idx, matched_idx)

        seg_i = min(matched_idx, n - 2)
        x1, y1 = float(self.ref_x[seg_i]), float(self.ref_y[seg_i])
        x2, y2 = float(self.ref_x[seg_i + 1]), float(self.ref_y[seg_i + 1])

        cte_est = self._signed_segment_cte(ex, ey, x1, y1, x2, y2)
        cte_gt = self._signed_segment_cte(gx, gy, x1, y1, x2, y2)

        self.p2_times.append(t)
        self.p2_gt_x.append(gx)
        self.p2_gt_y.append(gy)
        self.p2_cte_est.append(cte_est)
        self.p2_cte_gt.append(cte_gt)

    def sample_callback(self):
        if not self.recording or self.latest_gt_pose is None:
            return

        try:
            trans = self.tf_buffer.lookup_transform('map', 'base_link', rclpy.time.Time())
        except tf2_ros.TransformException:
            return

        now_sec = self.get_clock().now().nanoseconds * 1e-9
        if self.start_time is None:
            self.start_time = now_sec
        t = now_sec - self.start_time

        gx = self.latest_gt_pose.position.x
        gy = self.latest_gt_pose.position.y

        ex = trans.transform.translation.x
        ey = trans.transform.translation.y

        pos_err = math.hypot(ex - gx, ey - gy)

        self.times.append(t)
        self.gt_x.append(gx)
        self.gt_y.append(gy)
        self.est_x.append(ex)
        self.est_y.append(ey)
        self.pos_errors.append(pos_err)

        if self.current_state == 'PHASE_2':
            self._evaluate_phase2_cte(t, ex, ey, gx, gy)

    def save_plot(self):
        if self.saved or len(self.times) < 5:
            return
        self.saved = True

        t_arr = np.array(self.times)
        err_arr = np.array(self.pos_errors)

        rmse_pos = float(np.sqrt(np.mean(err_arr ** 2)))
        max_pos = float(np.max(err_arr))
        mean_pos = float(np.mean(err_arr))

        self.get_logger().info(
            f"Accuracy Summary -> 2D RMSE: {rmse_pos:.3f} m | Mean: {mean_pos:.3f} m | Max: {max_pos:.3f} m"
        )

        timestamp = datetime.now().strftime('%Y%m%d_%H%M%S')

        # 1. 2D Position Error vs Time
        fig_err, ax_pos = plt.subplots(figsize=(14, 8), dpi=150)
        ax_pos.plot(t_arr, err_arr, color='#1f77b4', linewidth=1.4, label='2D Position Error')
        ax_pos.axhline(rmse_pos, color='r', linestyle='--', linewidth=1.2, label=f'RMSE = {rmse_pos:.3f} m')
        ax_pos.set_title(
            f'2D Position Error (RMSE: {rmse_pos:.3f} m | Mean: {mean_pos:.3f} m | Max: {max_pos:.3f} m)'
        )
        ax_pos.set_xlabel('Time (s)')
        ax_pos.set_ylabel('Error (m)')
        ax_pos.grid(True, alpha=0.3)
        ax_pos.legend(loc='upper right')
        plt.tight_layout()

        err_path = os.path.join(self.output_dir, f'amcl_2d_error_{timestamp}.png')
        fig_err.savefig(err_path)
        plt.close(fig_err)

        # 2. 2D Trajectory & Spatial Error Heatmap
        fig_traj, ax_traj = plt.subplots(figsize=(14, 8), dpi=150)
        ax_traj.plot(self.gt_x, self.gt_y, 'k--', linewidth=1.5, label='Ground Truth')
        sc = ax_traj.scatter(
            self.est_x, self.est_y, c=err_arr, cmap='turbo', s=14, label='AMCL Estimate'
        )
        cbar = plt.colorbar(sc, ax=ax_traj, fraction=0.025, pad=0.02)
        cbar.set_label('2D Position Error (m)')
        ax_traj.set_title(
            f'2D Trajectory & Spatial Error (RMSE: {rmse_pos:.3f} m | Mean: {mean_pos:.3f} m | Max: {max_pos:.3f} m)'
        )
        ax_traj.set_xlabel('Map X (m)')
        ax_traj.set_ylabel('Map Y (m)')
        ax_traj.axis('equal')
        ax_traj.grid(True, alpha=0.3)
        ax_traj.legend(loc='upper right')
        plt.tight_layout()

        traj_path = os.path.join(self.output_dir, f'amcl_trajectory_{timestamp}.png')
        fig_traj.savefig(traj_path)
        plt.close(fig_traj)

        saved_paths = [err_path, traj_path]

        # 3 & 4. Phase 2 Path-Tracking (Cross-Track Error) Plots
        if len(self.p2_times) >= 5 and self.ref_x is not None:
            p2_t = np.array(self.p2_times)
            cte_est_signed = np.array(self.p2_cte_est)
            cte_gt_signed = np.array(self.p2_cte_gt)
            cte_est_abs = np.abs(cte_est_signed)
            cte_gt_abs = np.abs(cte_gt_signed)

            est_rmse = float(np.sqrt(np.mean(cte_est_abs ** 2)))
            est_mean = float(np.mean(cte_est_abs))
            est_p95 = float(np.percentile(cte_est_abs, 95))
            est_max = float(np.max(cte_est_abs))

            gt_rmse = float(np.sqrt(np.mean(cte_gt_abs ** 2)))
            gt_mean = float(np.mean(cte_gt_abs))
            gt_p95 = float(np.percentile(cte_gt_abs, 95))
            gt_max = float(np.max(cte_gt_abs))

            self.get_logger().info(
                f"Phase 2 Control Tracking (AMCL vs Path) -> "
                f"RMSE: {est_rmse:.3f} m | Mean: {est_mean:.3f} m | P95: {est_p95:.3f} m | Max: {est_max:.3f} m"
            )
            self.get_logger().info(
                f"Phase 2 Physical Tracking (GT vs Path)  -> "
                f"RMSE: {gt_rmse:.3f} m | Mean: {gt_mean:.3f} m | P95: {gt_p95:.3f} m | Max: {gt_max:.3f} m"
            )

            # 3. Cross-Track Error vs Time (Unsigned + Signed corner-cutting bias)
            fig_cte, (ax_abs, ax_sgn) = plt.subplots(2, 1, figsize=(14, 9), dpi=150, sharex=True)
            ax_abs.plot(p2_t, cte_est_abs, color='#1f77b4', linewidth=1.2, alpha=0.9, label=f'Control |CTE| (AMCL vs Path, RMSE={est_rmse:.3f} m)')
            ax_abs.plot(p2_t, cte_gt_abs, color='#d62728', linewidth=1.2, alpha=0.85, label=f'Physical |CTE| (GT vs Path, RMSE={gt_rmse:.3f} m)')
            ax_abs.axhline(est_rmse, color='#1f77b4', linestyle='--', linewidth=1.0, alpha=0.7)
            ax_abs.axhline(gt_rmse, color='#d62728', linestyle='--', linewidth=1.0, alpha=0.7)
            ax_abs.set_title(
                f'Phase 2 Cross-Track Error | Control RMSE: {est_rmse:.3f} m (P95: {est_p95:.3f} m) | '
                f'Physical RMSE: {gt_rmse:.3f} m (P95: {gt_p95:.3f} m, Max: {gt_max:.3f} m)'
            )
            ax_abs.set_ylabel('|Cross-Track Error| (m)')
            ax_abs.grid(True, alpha=0.3)
            ax_abs.legend(loc='upper right')

            ax_sgn.plot(p2_t, cte_est_signed, color='#1f77b4', linewidth=1.1, alpha=0.85, label='Control Signed CTE (+Left / -Right)')
            ax_sgn.plot(p2_t, cte_gt_signed, color='#d62728', linewidth=1.1, alpha=0.75, label='Physical Signed CTE (+Left / -Right)')
            ax_sgn.axhline(0.0, color='k', linestyle='-', linewidth=0.9, alpha=0.5)
            ax_sgn.set_xlabel('Mission Time (s)')
            ax_sgn.set_ylabel('Signed CTE (m)')
            ax_sgn.grid(True, alpha=0.3)
            ax_sgn.legend(loc='upper right')
            plt.tight_layout()

            cte_path = os.path.join(self.output_dir, f'path_tracking_error_{timestamp}.png')
            fig_cte.savefig(cte_path)
            plt.close(fig_cte)
            saved_paths.append(cte_path)

            # 4. Spatial Cross-Track Error Heatmap on Rink
            fig_sp, ax_sp = plt.subplots(figsize=(14, 8), dpi=150)
            ax_sp.plot(self.ref_x, self.ref_y, 'k--', linewidth=1.1, alpha=0.55, label='Planned Phase 2 Path')
            sc_cte = ax_sp.scatter(
                self.p2_gt_x, self.p2_gt_y, c=cte_gt_abs, cmap='turbo', s=14, label='Ground Truth (colored by |CTE|)'
            )
            cbar_cte = plt.colorbar(sc_cte, ax=ax_sp, fraction=0.025, pad=0.02)
            cbar_cte.set_label('Physical |Cross-Track Error| (m)')
            ax_sp.set_title(
                f'Phase 2 Spatial Path-Tracking Error (Physical RMSE: {gt_rmse:.3f} m | Mean: {gt_mean:.3f} m | Max: {gt_max:.3f} m)'
            )
            ax_sp.set_xlabel('Map X (m)')
            ax_sp.set_ylabel('Map Y (m)')
            ax_sp.axis('equal')
            ax_sp.grid(True, alpha=0.3)
            ax_sp.legend(loc='upper right')
            plt.tight_layout()

            sp_path = os.path.join(self.output_dir, f'path_tracking_spatial_{timestamp}.png')
            fig_sp.savefig(sp_path)
            plt.close(fig_sp)
            saved_paths.append(sp_path)

        self.get_logger().info("Saved plots to:\n  " + "\n  ".join(saved_paths))


def main(args=None):
    rclpy.init(args=args)
    node = PoseEvaluatorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.save_plot()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()