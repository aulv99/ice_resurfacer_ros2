#!/usr/bin/env python3

import math
import numpy as np
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import LaserScan
import tf2_ros


class ScanMergerNode(Node):
    def __init__(self):
        super().__init__('scan_merger')

        # --- Configuration ---
        self.target_frame = 'base_link'
        self.num_beams = 720                      # 0.5 deg angular resolution across 360 deg
        self.angle_min = -math.pi
        self.angle_increment = (2.0 * math.pi) / self.num_beams
        self.angle_max = self.angle_min + (self.num_beams - 1) * self.angle_increment
        self.range_min = 0.1
        self.range_max = 75.0                     # Slightly above 70 m to allow base_link offset
        self.max_rear_age_sec = 0.25              # Ignore stale rear scans

        # --- TF2 ---
        self.tf_buffer = tf2_ros.Buffer()
        self.tf_listener = tf2_ros.TransformListener(self.tf_buffer, self)

        # --- Latest Rear Scan Cache ---
        self.latest_rear_scan = None

        # --- Subscribers & Publisher ---
        self.front_sub = self.create_subscription(
            LaserScan, '/scan_front', self.front_callback, 10
        )
        self.rear_sub = self.create_subscription(
            LaserScan, '/scan_rear', self.rear_callback, 10
        )
        self.merged_pub = self.create_publisher(LaserScan, '/scan', 10)

        self.get_logger().info("Scan Merger Active: /scan_front + /scan_rear -> /scan")

    def rear_callback(self, msg):
        self.latest_rear_scan = msg

    def _scan_to_base_xy(self, msg):
        try:
            trans = self.tf_buffer.lookup_transform(
                self.target_frame, msg.header.frame_id, rclpy.time.Time()
            )
        except tf2_ros.TransformException:
            return None, None

        ranges = np.asarray(msg.ranges, dtype=np.float32)
        angles = msg.angle_min + np.arange(len(ranges), dtype=np.float32) * msg.angle_increment

        valid = np.isfinite(ranges) & (ranges >= msg.range_min) & (ranges <= msg.range_max)
        ranges = ranges[valid]
        angles = angles[valid]

        if ranges.size == 0:
            return np.empty(0, dtype=np.float32), np.empty(0, dtype=np.float32)

        x_local = ranges * np.cos(angles)
        y_local = ranges * np.sin(angles)

        q = trans.transform.rotation
        yaw = math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z),
        )
        cos_y = math.cos(yaw)
        sin_y = math.sin(yaw)
        tx = trans.transform.translation.x
        ty = trans.transform.translation.y

        x_base = x_local * cos_y - y_local * sin_y + tx
        y_base = x_local * sin_y + y_local * cos_y + ty
        return x_base, y_base

    def front_callback(self, front_msg):
        xs = []
        ys = []

        fx, fy = self._scan_to_base_xy(front_msg)
        if fx is None:
            return
        if fx.size > 0:
            xs.append(fx)
            ys.append(fy)

        # Include rear scan if available and fresh relative to front scan
        if self.latest_rear_scan is not None:
            rear_msg = self.latest_rear_scan
            front_t = front_msg.header.stamp.sec + front_msg.header.stamp.nanosec * 1e-9
            rear_t = rear_msg.header.stamp.sec + rear_msg.header.stamp.nanosec * 1e-9
            if abs(front_t - rear_t) <= self.max_rear_age_sec:
                rx, ry = self._scan_to_base_xy(rear_msg)
                if rx is not None and rx.size > 0:
                    xs.append(rx)
                    ys.append(ry)

        merged_ranges = np.full(self.num_beams, np.inf, dtype=np.float32)

        if xs:
            x_all = np.concatenate(xs)
            y_all = np.concatenate(ys)

            r_all = np.hypot(x_all, y_all)
            a_all = np.arctan2(y_all, x_all)

            in_range = (r_all >= self.range_min) & (r_all <= self.range_max)
            r_all = r_all[in_range]
            a_all = a_all[in_range]

            if r_all.size > 0:
                bins = np.floor((a_all - self.angle_min) / self.angle_increment).astype(np.int32)
                bins = np.clip(bins, 0, self.num_beams - 1)
                np.minimum.at(merged_ranges, bins, r_all)

        out = LaserScan()
        out.header.stamp = front_msg.header.stamp
        out.header.frame_id = self.target_frame
        out.angle_min = float(self.angle_min)
        out.angle_max = float(self.angle_max)
        out.angle_increment = float(self.angle_increment)
        out.time_increment = 0.0
        out.scan_time = front_msg.scan_time
        out.range_min = float(self.range_min)
        out.range_max = float(self.range_max)
        out.ranges = merged_ranges.tolist()

        self.merged_pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = ScanMergerNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()