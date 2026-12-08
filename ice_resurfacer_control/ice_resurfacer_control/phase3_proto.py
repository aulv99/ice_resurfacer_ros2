#!/usr/bin/env python3

import math
import os
import rclpy
from rclpy.node import Node
from rclpy.action import ActionClient
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import Quaternion, Twist
from nav2_msgs.action import NavigateToPose
from std_msgs.msg import String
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


def normalize_angle(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


class Phase1PrototypeNode(Node):
    def __init__(self):
        super().__init__('phase1_prototype')

        # --- Tunable Parameters ---
        # Waypoint 1: Direct from garage through doorway to current Phase 1B staging (skips 1A)
        self.declare_parameter('wp1_x', -10.0)
        self.declare_parameter('wp1_y', -13.0)
        self.declare_parameter('wp1_yaw', math.pi)

        # Waypoint 2: Next to bottom wall, facing the garage (West / pi rad)
        self.declare_parameter('wall_x', -17.0)
        self.declare_parameter('wall_y', -13.5)
        self.declare_parameter('wall_yaw', math.pi)

        self.waypoints = [
            (
                'PHASE_1B_STAGING',
                float(self.get_parameter('wp1_x').value),
                float(self.get_parameter('wp1_y').value),
                float(self.get_parameter('wp1_yaw').value),
            ),
            (
                'PHASE_1C_WALL_ALIGN',
                float(self.get_parameter('wall_x').value),
                float(self.get_parameter('wall_y').value),
                float(self.get_parameter('wall_yaw').value),
            ),
        ]

        # Forward-only Dubins BT (prevents OMPL Reeds-Shepp analytic expansion from picking reverse arcs)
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
        self.forward_bt_xml = str(self.get_parameter('forward_bt_xml').value)

        # --- ROS Interfaces ---
        self._nav_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.cmd_vel_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.state_pub = self.create_publisher(String, '/mission_state', 10)

        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        self.state = 'INIT'
        self.current_wp_idx = 0
        self.nav_goal_handle = None

        self.startup_timer = self.create_timer(0.5, self._start_once)

    def _set_state(self, new_state):
        self.state = new_state
        msg = String()
        msg.data = new_state
        self.state_pub.publish(msg)
        self.get_logger().info(f"[Phase1 Prototype] State -> {new_state}")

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

    def _start_once(self):
        self.startup_timer.cancel()
        self.get_logger().info("Waiting for navigate_to_pose action server...")
        self._nav_client.wait_for_server()
        self._send_next_waypoint()

    def _send_next_waypoint(self):
        if self.current_wp_idx >= len(self.waypoints):
            self._stop_robot()
            self._set_state('IDLE')
            self.get_logger().info("Phase 1 prototype complete — aligned next to bottom wall.")
            return

        label, tx, ty, tyaw = self.waypoints[self.current_wp_idx]
        self._set_state(label)
        self.get_logger().info(
            f"Sending waypoint {self.current_wp_idx + 1}/{len(self.waypoints)} ({label}): "
            f"x={tx:.2f}, y={ty:.2f}, yaw={math.degrees(tyaw):.1f} deg"
        )

        goal = NavigateToPose.Goal()
        goal.behavior_tree = self.forward_bt_xml
        goal.pose.header.frame_id = 'map'
        goal.pose.header.stamp = self.get_clock().now().to_msg()
        goal.pose.pose.position.x = tx
        goal.pose.pose.position.y = ty
        goal.pose.pose.orientation = quat_from_yaw(tyaw)

        future = self._nav_client.send_goal_async(goal)
        future.add_done_callback(self._goal_response_callback)

    def _goal_response_callback(self, future):
        handle = future.result()
        if not handle.accepted:
            label = self.waypoints[self.current_wp_idx][0]
            self.get_logger().error(f"Waypoint {label} rejected by Nav2!")
            self._stop_robot()
            self._set_state('IDLE')
            return

        self.nav_goal_handle = handle
        handle.get_result_async().add_done_callback(self._goal_result_callback)

    def _goal_result_callback(self, future):
        self.nav_goal_handle = None
        result = future.result()
        label, tx, ty, tyaw = self.waypoints[self.current_wp_idx]

        if result.status == GoalStatus.STATUS_SUCCEEDED:
            pose = self._get_map_pose()
            if pose is not None:
                rx, ry, ryaw = pose
                pos_err = math.hypot(tx - rx, ty - ry)
                yaw_err_deg = math.degrees(normalize_angle(tyaw - ryaw))
                self.get_logger().info(
                    f"Reached {label} at map ({rx:.2f}, {ry:.2f}, yaw={math.degrees(ryaw):.1f} deg) | "
                    f"err: dx={tx - rx:+.2f} m, dy={ty - ry:+.2f} m (dist={pos_err:.2f} m), "
                    f"dyaw={yaw_err_deg:+.1f} deg"
                )
            else:
                self.get_logger().info(f"Reached {label}.")

            self.current_wp_idx += 1
            self._send_next_waypoint()
        else:
            self.get_logger().error(f"Waypoint {label} failed with status: {result.status}")
            self._stop_robot()
            self._set_state('IDLE')


def main(args=None):
    rclpy.init(args=args)
    node = Phase1PrototypeNode()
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
