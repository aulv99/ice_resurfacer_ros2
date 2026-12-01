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
from nav_msgs.msg import Odometry
from std_msgs.msg import String
import tf2_ros


def yaw_from_quat(q):
    siny_cosp = 2.0 * (q.w * q.z + q.x * q.y)
    cosy_cosp = 1.0 - 2.0 * (q.y * q.y + q.z * q.z)
    return math.atan2(siny_cosp, cosy_cosp)


def normalize_angle(angle):
    return (angle + math.pi) % (2.0 * math.pi) - math.pi


class PoseEvaluatorNode(Node):
    def __init__(self):
        super().__init__('position_error')

        self.declare_parameter('gt_topic', '/ground_truth_pose')
        self.declare_parameter('gt_msg_type', 'auto')  # 'auto', 'Odometry', or 'PoseStamped'
        self.declare_parameter('output_dir', os.path.expanduser('~/ros2_ws'))

        self.gt_topic = self.get_parameter('gt_topic').get_parameter_value().string_value
        self.gt_msg_type = self.get_parameter('gt_msg_type').get_parameter_value().string_value
        self.output_dir = self.get_parameter('output_dir').get_parameter_value().string_value
        os.makedirs(self.output_dir, exist_ok=True)

        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        self.latest_gt_pose = None
        self.gt_sub = None
        self.recording = False
        self.start_time = None
        self.saved = False

        self._reset_buffers()

        self.state_sub = self.create_subscription(String, '/mission_state', self.state_callback, 10)
        self.timer = self.create_timer(0.1, self.sample_callback)  # 10 Hz sampling
        self.sub_check_timer = self.create_timer(1.0, self._ensure_gt_subscription)

        self.get_logger().info(
            f"Pose Evaluator ready (waiting for PHASE_1A | GT: {self.gt_topic} -> {self.output_dir})"
        )

    def _reset_buffers(self):
        self.times = []
        self.gt_x, self.gt_y, self.gt_yaw = [], [], []
        self.est_x, self.est_y, self.est_yaw = [], [], []
        self.pos_errors = []
        self.yaw_errors_deg = []
        self.start_time = None
        self.saved = False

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

        if state == 'PHASE_1A' and not self.recording:
            self._reset_buffers()
            self.recording = True
            self.get_logger().info("Aloitetaan paikannustarkkuuden arviointi...")

        elif state in ('IDLE', 'STANDBY', 'DONE') and self.recording:
            self.recording = False
            self.get_logger().info(f"Tallennetaan paikannustarkkuuslokia...")
            self.save_plot()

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
        gyaw = yaw_from_quat(self.latest_gt_pose.orientation)

        ex = trans.transform.translation.x
        ey = trans.transform.translation.y
        eyaw = yaw_from_quat(trans.transform.rotation)

        pos_err = math.hypot(ex - gx, ey - gy)
        yaw_err_deg = math.degrees(normalize_angle(eyaw - gyaw))

        self.times.append(t)
        self.gt_x.append(gx)
        self.gt_y.append(gy)
        self.gt_yaw.append(gyaw)
        self.est_x.append(ex)
        self.est_y.append(ey)
        self.est_yaw.append(eyaw)
        self.pos_errors.append(pos_err)
        self.yaw_errors_deg.append(yaw_err_deg)

    def save_plot(self):
        if self.saved or len(self.times) < 5:
            return
        self.saved = True

        t_arr = np.array(self.times)
        err_arr = np.array(self.pos_errors)
        yaw_arr = np.array(self.yaw_errors_deg)

        rmse_pos = float(np.sqrt(np.mean(err_arr ** 2)))
        max_pos = float(np.max(err_arr))
        mean_pos = float(np.mean(err_arr))
        rmse_yaw = float(np.sqrt(np.mean(yaw_arr ** 2)))
        max_yaw = float(np.max(np.abs(yaw_arr)))

        self.get_logger().info(
            f"Accuracy Summary -> 2D RMSE: {rmse_pos:.3f} m | Mean: {mean_pos:.3f} m | "
            f"Max: {max_pos:.3f} m | Yaw RMSE: {rmse_yaw:.2f} deg | Max Yaw: {max_yaw:.2f} deg"
        )

        fig = plt.figure(figsize=(14, 8), dpi=150)
        gs = fig.add_gridspec(2, 2, width_ratios=[1.3, 1.0])

        # Panel 1 (Left): 2D Trajectory Colored by Position Error
        ax_traj = fig.add_subplot(gs[:, 0])
        ax_traj.plot(self.gt_x, self.gt_y, 'k--', linewidth=1.5, label='Ground Truth')
        sc = ax_traj.scatter(
            self.est_x, self.est_y, c=err_arr, cmap='turbo', s=12, label='AMCL Estimate'
        )
        cbar = plt.colorbar(sc, ax=ax_traj, fraction=0.03, pad=0.04)
        cbar.set_label('2D Position Error (m)')
        ax_traj.set_title('2D Trajectory & Spatial Error Heatmap')
        ax_traj.set_xlabel('Map X (m)')
        ax_traj.set_ylabel('Map Y (m)')
        ax_traj.axis('equal')
        ax_traj.grid(True, alpha=0.3)
        ax_traj.legend(loc='upper right')

        # Panel 2 (Top Right): 2D Euclidean Error vs Time
        ax_pos = fig.add_subplot(gs[0, 1])
        ax_pos.plot(t_arr, err_arr, color='#1f77b4', linewidth=1.3)
        ax_pos.axhline(rmse_pos, color='r', linestyle='--', linewidth=1.0, label=f'RMSE = {rmse_pos:.3f} m')
        ax_pos.set_title(f'2D Position Error (RMSE: {rmse_pos:.3f} m, Max: {max_pos:.3f} m)')
        ax_pos.set_xlabel('Time (s)')
        ax_pos.set_ylabel('Error (m)')
        ax_pos.grid(True, alpha=0.3)
        ax_pos.legend(loc='upper right')

        # Panel 3 (Bottom Right): Heading Error vs Time
        ax_yaw = fig.add_subplot(gs[1, 1])
        ax_yaw.plot(t_arr, yaw_arr, color='#ff7f0e', linewidth=1.3)
        ax_yaw.axhline(0.0, color='k', linestyle=':', linewidth=1.0)
        ax_yaw.set_title(f'Heading Error (RMSE: {rmse_yaw:.2f}°, Max: {max_yaw:.2f}°)')
        ax_yaw.set_xlabel('Time (s)')
        ax_yaw.set_ylabel('Yaw Error (deg)')
        ax_yaw.grid(True, alpha=0.3)

        plt.tight_layout()
        timestamp = datetime.now().strftime('%Y%m%d_%H%M%S')
        out_path = os.path.join(self.output_dir, f'amcl_accuracy_{timestamp}.png')
        fig.savefig(out_path)
        plt.close(fig)
        self.get_logger().info(f"Saved plot to: {out_path}")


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