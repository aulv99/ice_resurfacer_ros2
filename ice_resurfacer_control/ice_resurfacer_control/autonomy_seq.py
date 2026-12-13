#!/usr/bin/env python3
"""Master autonomy mission orchestrator for the autonomous ice resurfacer."""

import math
import numpy as np
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import (
    QoSDurabilityPolicy,
    QoSProfile,
    QoSReliabilityPolicy,
    qos_profile_sensor_data,
)
from action_msgs.msg import GoalStatus
from geometry_msgs.msg import PoseStamped, Twist
from nav2_msgs.action import NavigateToPose
from nav2_msgs.msg import SpeedLimit
from nav_msgs.msg import OccupancyGrid, Odometry, Path
from sensor_msgs.msg import JointState, LaserScan
from std_msgs.msg import Float32, String
from std_srvs.srv import Trigger
from tf2_ros import Buffer, TransformException, TransformListener
from visualization_msgs.msg import Marker

from .coverage_tracker import IceCoverageTracker
from .geometry_utils import normalize_angle, quat_to_yaw, yaw_to_quat
from .path_planner import (
    DEFAULT_RINK,
    DEFAULT_SPEEDS,
    RinkGeometry,
    SpeedProfile,
    generate_resurfacing_path,
    generate_snowpit_reverse_path,
)
from .pure_pursuit import PurePursuitController
from .snowpile_detector import SnowpileConfig, SnowpileDetector


STATE_DESCRIPTIONS = {
    'PHASE_1A': '1A: Ajetaan jäälle',
    'PHASE_2': '2: Jäänajo',
    'PHASE_3A': '3A: Ajetaan pois jäältä',
    'PHASE_3B': '3B: Ajetaan lumentyhjäyspaikalle',
    'PHASE_3C': '3C: Peruutetaan pois lumentyhjäyspaikalta',
    'PHASE_3D': '3D: Ajetaan takaisin talliin',
    'IDLE': 'Valmiudessa',
    'HALTED': 'Hätäseis',
    'PAUSED': 'Tauko',
}

NAV2_SPEED_LIMIT_PHASES = {'PHASE_1A', 'PHASE_3A', 'PHASE_3D'}


class ZamboniMasterNode(Node):
    """High-level mission state machine coordinating Phases 1A, 2, and 3A-3D."""

    def __init__(self):
        super().__init__('Zamboni_AI')

        # --- Parameters & Core Composed Modules ---
        self._declare_and_load_parameters()
        self.pursuit = PurePursuitController(speeds=self.speeds)
        self.coverage = IceCoverageTracker(rink=self.rink)
        self.coverage_update_counter = 0
        self.snowpile = SnowpileDetector(self.snowpile_cfg)

        # --- Action Clients & Publishers ---
        self._nav_to_pose_client = ActionClient(self, NavigateToPose, 'navigate_to_pose')
        self.cmd_vel_pub = self.create_publisher(Twist, '/cmd_vel', 10)
        self.state_pub = self.create_publisher(String, '/mission_state', 10)
        self.rviz_path_pub = self.create_publisher(Path, '/zamboni_static_path', 10)
        self.reverse_plan_pub = self.create_publisher(Path, '/plan', 10)
        self.pile_marker_pub = self.create_publisher(Marker, '/detected_pile_marker', 10)
        self.speed_limit_pub = self.create_publisher(SpeedLimit, '/speed_limit', 10)
        self.coverage_pub = self.create_publisher(OccupancyGrid, '/ice_coverage_map', 1)
        self.coverage_percent_pub = self.create_publisher(Float32, '/ice_coverage_percent', 10)

        # --- ROS 2 Services ---
        self.start_srv = self.create_service(Trigger, '/start_sequence', self.start_callback)
        self.stop_srv = self.create_service(Trigger, '/stop_sequence', self.stop_callback)
        self.reset_srv = self.create_service(Trigger, '/reset_zamboni', self.reset_callback)
        self.pause_srv = self.create_service(Trigger, '/pause_sequence', self.pause_callback)
        self.resume_srv = self.create_service(Trigger, '/resume_sequence', self.resume_callback)

        # --- TF2 Listener ---
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)

        # --- Mission & Safety State ---
        self.is_running = False
        self.mission_state = 'IDLE'
        self.previous_mission_state = None
        self.paused_by_safety = False
        self.auto_resume_timer = None
        self.nav_goal_handle = None
        self.nav_goal_seq = 0
        self.delay_timer = None
        self.current_nav2_speed_limit = 0.0
        self.conditioner_joint_pos = None
        self.last_odom_vx = 0.0

        self.phase3b_unloading = False
        self.phase3c_reversed = False

        self.lidar_safety_status = 'CLEAR'
        self.vision_safety_status = 'CLEAR'
        self.current_safety_status = 'CLEAR'

        # --- Subscribers ---
        self.odom_sub = self.create_subscription(
            Odometry, '/odometry/filtered', self.odom_callback, qos_profile_sensor_data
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
        self.safety_sub = self.create_subscription(String, '/safety_status', self.safety_status_callback, 10)
        self.vision_safety_sub = self.create_subscription(
            String, '/vision_safety', self.vision_safety_callback, 10
        )

    def _declare_and_load_parameters(self):
        # Rink & conditioner geometry
        self.declare_parameter('rink_length', DEFAULT_RINK.rink_length)
        self.declare_parameter('rink_width', DEFAULT_RINK.rink_width)
        self.declare_parameter('corner_radius', DEFAULT_RINK.corner_radius)
        self.declare_parameter('conditioner_width', DEFAULT_RINK.conditioner_width)
        self.declare_parameter('conditioner_length', DEFAULT_RINK.conditioner_length)
        self.declare_parameter('conditioner_offset_x', DEFAULT_RINK.conditioner_offset_x)
        self.declare_parameter('conditioner_down_threshold', 0.15)
        self.declare_parameter('lane_spacing', DEFAULT_RINK.lane_spacing)
        self.declare_parameter('point_spacing', DEFAULT_RINK.point_spacing)
        self.declare_parameter('margin_straight', DEFAULT_RINK.margin_straight)
        self.declare_parameter('margin_corner', DEFAULT_RINK.margin_corner)
        self.declare_parameter('margin_garage_corner', DEFAULT_RINK.margin_garage_corner)

        # Tiered speed profiles & longitudinal ramps
        self.declare_parameter('outer_wall_straight_speed', DEFAULT_SPEEDS.outer_wall_straight)
        self.declare_parameter('outer_wall_corner_speed', DEFAULT_SPEEDS.outer_wall_corner)
        self.declare_parameter('garage_corner_speed', DEFAULT_SPEEDS.garage_corner)
        self.declare_parameter('inner_wall_straight_speed', DEFAULT_SPEEDS.inner_wall_straight)
        self.declare_parameter('inner_wall_corner_speed', DEFAULT_SPEEDS.inner_wall_corner)
        self.declare_parameter('sweep_straight_speed', DEFAULT_SPEEDS.sweep_straight)
        self.declare_parameter('sweep_corner_speed', DEFAULT_SPEEDS.sweep_corner)
        self.declare_parameter('exit_arc_speed', DEFAULT_SPEEDS.exit_arc)
        self.declare_parameter('staging_speed', DEFAULT_SPEEDS.staging)
        self.declare_parameter('caution_speed', DEFAULT_SPEEDS.caution)
        self.declare_parameter('reverse_caution_speed', 0.30)
        self.declare_parameter('max_linear_accel', DEFAULT_SPEEDS.max_linear_accel)
        self.declare_parameter('max_linear_decel', DEFAULT_SPEEDS.max_linear_decel)
        self.declare_parameter('path_braking_decel', DEFAULT_SPEEDS.path_braking_decel)
        self.declare_parameter('exit_stop_decel', DEFAULT_SPEEDS.exit_stop_decel)
        self.declare_parameter('exit_stop_speed', DEFAULT_SPEEDS.exit_stop_speed)

        # Safety auto-resume & garage geofence
        self.declare_parameter('safety_auto_resume_sec', 3.0)
        self.declare_parameter('garage_geofence_x_min', -38.0)
        self.declare_parameter('garage_geofence_x_max', -32.0)
        self.declare_parameter('garage_geofence_y_min', -12.0)
        self.declare_parameter('garage_geofence_y_max', -8.0)

        self.rink = RinkGeometry(
            rink_length=float(self.get_parameter('rink_length').value),
            rink_width=float(self.get_parameter('rink_width').value),
            corner_radius=float(self.get_parameter('corner_radius').value),
            conditioner_width=float(self.get_parameter('conditioner_width').value),
            conditioner_length=float(self.get_parameter('conditioner_length').value),
            conditioner_offset_x=float(self.get_parameter('conditioner_offset_x').value),
            lane_spacing=float(self.get_parameter('lane_spacing').value),
            point_spacing=float(self.get_parameter('point_spacing').value),
            margin_straight=float(self.get_parameter('margin_straight').value),
            margin_corner=float(self.get_parameter('margin_corner').value),
            margin_garage_corner=float(self.get_parameter('margin_garage_corner').value),
        )
        self.conditioner_down_threshold = float(self.get_parameter('conditioner_down_threshold').value)

        self.speeds = SpeedProfile(
            outer_wall_straight=float(self.get_parameter('outer_wall_straight_speed').value),
            outer_wall_corner=float(self.get_parameter('outer_wall_corner_speed').value),
            garage_corner=float(self.get_parameter('garage_corner_speed').value),
            inner_wall_straight=float(self.get_parameter('inner_wall_straight_speed').value),
            inner_wall_corner=float(self.get_parameter('inner_wall_corner_speed').value),
            sweep_straight=float(self.get_parameter('sweep_straight_speed').value),
            sweep_corner=float(self.get_parameter('sweep_corner_speed').value),
            exit_arc=float(self.get_parameter('exit_arc_speed').value),
            staging=float(self.get_parameter('staging_speed').value),
            caution=float(self.get_parameter('caution_speed').value),
            max_linear_accel=float(self.get_parameter('max_linear_accel').value),
            max_linear_decel=float(self.get_parameter('max_linear_decel').value),
            path_braking_decel=float(self.get_parameter('path_braking_decel').value),
            exit_stop_decel=float(self.get_parameter('exit_stop_decel').value),
            exit_stop_speed=float(self.get_parameter('exit_stop_speed').value),
        )
        self.reverse_caution_speed = float(self.get_parameter('reverse_caution_speed').value)
        self.safety_auto_resume_sec = float(self.get_parameter('safety_auto_resume_sec').value)
        self.garage_geofence_x_min = float(self.get_parameter('garage_geofence_x_min').value)
        self.garage_geofence_x_max = float(self.get_parameter('garage_geofence_x_max').value)
        self.garage_geofence_y_min = float(self.get_parameter('garage_geofence_y_min').value)
        self.garage_geofence_y_max = float(self.get_parameter('garage_geofence_y_max').value)

        # Phase 1 direct forward-only wall alignment
        self.declare_parameter('phase1_wall_x', -10.0)
        self.declare_parameter('phase1_wall_y', -13.0)
        self.declare_parameter('phase1_wall_yaw', math.pi)

        # Phase 3 staging, snow-pit docking, reverse & garage park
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

        self.staging_x = float(self.get_parameter('staging_x').value)
        self.staging_y = float(self.get_parameter('staging_y').value)
        self.staging_yaw = float(self.get_parameter('staging_yaw').value)
        self.unload_duration = float(self.get_parameter('unload_duration_sec').value)

        self.reverse_x = float(self.get_parameter('reverse_x').value)
        self.reverse_y = float(self.get_parameter('reverse_y').value)
        self.reverse_yaw = float(self.get_parameter('reverse_yaw').value)

        self.garage_x = float(self.get_parameter('garage_x').value)
        self.garage_y = float(self.get_parameter('garage_y').value)
        self.garage_yaw = float(self.get_parameter('garage_yaw').value)

        self.snowpile_cfg = SnowpileConfig(
            pit_x_min=float(self.get_parameter('pit_x_min').value),
            pit_x_max=float(self.get_parameter('pit_x_max').value),
            pit_y_min=float(self.get_parameter('pit_y_min').value),
            pit_y_max=float(self.get_parameter('pit_y_max').value),
            wall_subtraction_margin=float(self.get_parameter('wall_subtraction_margin').value),
            detect_x_min=float(self.get_parameter('detect_x_min').value),
            detect_y_abs_max=float(self.get_parameter('detect_y_abs_max').value),
            min_cluster_points=int(self.get_parameter('min_cluster_points').value),
            min_cluster_width=float(self.get_parameter('min_cluster_width').value),
            max_cluster_width=float(self.get_parameter('max_cluster_width').value),
            min_surface_roughness=float(self.get_parameter('min_surface_roughness').value),
            required_confirm_frames=int(self.get_parameter('required_confirm_frames').value),
            bumper_x_offset=float(self.get_parameter('bumper_x_offset').value),
            target_standoff=float(self.get_parameter('target_standoff').value),
            dock_speed=float(self.get_parameter('dock_speed').value),
            fallback_min_y=float(self.get_parameter('fallback_min_y').value),
        )

    # ============================================================
    # SERVICE CALLBACKS (UI START / STOP / PAUSE / RESUME / RESET)
    # ============================================================
    def start_callback(self, request, response):
        if self.mission_state != 'IDLE':
            self.get_logger().warn('Aloitus estetty. Laitteisto ei ole valmiudessa.')
            response.success = False
            response.message = 'Virhe: Jääkone ei ole valmiina'
            return response

        if self.is_running:
            response.success = False
            response.message = 'Jäänajo on jo käynnissä'
            return response

        if self._get_effective_safety_status('PHASE_1A') == 'STOP':
            self.get_logger().warn('Aloitus estetty: Este havaittu edessä!')
            response.success = False
            response.message = 'Este edessä. Poista este ennen aloitusta.'
            return response

        self.is_running = True
        self.paused_by_safety = False
        self._cancel_auto_resume_timer()
        self.get_logger().info('Jäänajo aloitettu ohjauspaneelista')
        self.start_phase_1_transit()

        response.success = True
        response.message = 'Sequence started successfully.'
        return response

    def stop_callback(self, request, response):
        if not self.is_running:
            response.success = False
            response.message = 'Already stopped.'
            return response

        self.is_running = False
        self.paused_by_safety = False
        self._cancel_auto_resume_timer()
        self._set_nav2_speed_limit(0.0)
        self.get_logger().warn('Jäänajo keskeytetty')
        self.set_and_publish_state('HALTED')

        self._cancel_active_timers_and_goals('Perutaan reitti...')
        self.publish_zero_velocity()

        response.success = True
        response.message = 'Emergency Stop executed.'
        return response

    def reset_callback(self, request, response):
        if self.mission_state != 'HALTED':
            response.success = False
            response.message = 'Laitteisto ei ole Hätäseis-tilassa'
            return response

        pose = self._get_map_pose()
        if pose is None:
            self.get_logger().error('Sijaintia ei voida varmistaa TF:stä')
            response.success = False
            response.message = 'Sijainnin varmistus epäonnistui.'
            return response

        rx, ry, _ = pose
        if (
            self.garage_geofence_x_min <= rx <= self.garage_geofence_x_max
            and self.garage_geofence_y_min <= ry <= self.garage_geofence_y_max
        ):
            self.get_logger().info('Jääkone on turvallisesti tallissa. Viat kuitattu.')
            self.coverage_reset()
            self.phase3b_unloading = False
            self.phase3c_reversed = False
            self.set_and_publish_state('IDLE')
            response.success = True
            response.message = 'Jääkone on nollattu ja valmiudessa'
        else:
            self.get_logger().warn('Kuittaus estetty. Jääkone ei ole tallissa')
            response.success = False
            response.message = 'Siirrä jääkone talliin'

        return response

    def pause_callback(self, request, response):
        if self.mission_state in ['IDLE', 'HALTED', 'PAUSED']:
            response.success = False
            response.message = f'Cannot pause from current state: {self.mission_state}'
            return response

        self.previous_mission_state = self.mission_state
        self.paused_by_safety = False
        self._cancel_auto_resume_timer()
        self._set_nav2_speed_limit(0.0)
        self.set_and_publish_state('PAUSED')

        self._cancel_active_timers_and_goals('Perutaan aktiivinen Nav2-tavoite tauon ajaksi...')
        self.publish_zero_velocity()

        self.get_logger().warn('Sekvenssi pysäytetty')
        response.success = True
        response.message = 'Sekvenssi pysäytetty onnistuneesti'
        return response

    def resume_callback(self, request, response):
        if self.mission_state != 'PAUSED':
            response.success = False
            response.message = 'Ei voida jatkaa. Sekvenssi ei ole PAUSED-tilassa'
            return response

        if self._get_effective_safety_status(self.previous_mission_state) == 'STOP':
            self.get_logger().warn('Jatkaminen estetty: Este on edelleen edessä!')
            response.success = False
            response.message = 'Este edelleen edessä. Poista este ennen jatkamista.'
            return response

        self.paused_by_safety = False
        self._cancel_auto_resume_timer()
        restored_state = self._resume_mission()

        self.get_logger().info(f'Sekvenssi palautettu ({restored_state}). Jatketaan jäänajoa.')
        response.success = True
        response.message = 'Sekvenssiä jatkettu'
        return response

    def _resume_mission(self):
        restored_state = self.previous_mission_state
        self.previous_mission_state = None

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
            elif len(self.pursuit.path_x) > 0 and self.pursuit.reverse:
                self.pursuit.reset_velocity()
                self.set_and_publish_state('PHASE_3C')
            else:
                self.start_exit_maneuver_3c()
        elif restored_state is not None:
            self.set_and_publish_state(restored_state)

        return restored_state

    # ============================================================
    # SHARED HELPERS, SAFETY INTERLOCKS & AUTO-RESUME
    # ============================================================
    def _cancel_active_timers_and_goals(self, cancel_log_msg=None):
        self.nav_goal_seq += 1
        if self.delay_timer is not None:
            self.delay_timer.cancel()
            self.delay_timer = None
        if self.nav_goal_handle is not None:
            if cancel_log_msg:
                self.get_logger().info(cancel_log_msg)
            self.nav_goal_handle.cancel_goal_async()
            self.nav_goal_handle = None

    def _cancel_auto_resume_timer(self):
        if self.auto_resume_timer is not None:
            self.auto_resume_timer.cancel()
            self.auto_resume_timer = None

    def publish_zero_velocity(self):
        self.pursuit.reset_velocity()
        self.cmd_vel_pub.publish(Twist())
        self.get_logger().info('Jääkone pysäytetty')

    def _get_map_pose(self):
        try:
            t = self.tf_buffer.lookup_transform('map', 'base_link', rclpy.time.Time())
            return (
                t.transform.translation.x,
                t.transform.translation.y,
                quat_to_yaw(t.transform.rotation),
            )
        except TransformException:
            return None

    def joint_state_callback(self, msg):
        try:
            idx = msg.name.index('conditioner_joint')
            if idx < len(msg.position):
                self.conditioner_joint_pos = float(msg.position[idx])
        except ValueError:
            pass

    def _set_nav2_speed_limit(self, limit_mps: float):
        limit_mps = float(limit_mps)
        if abs(limit_mps - self.current_nav2_speed_limit) < 1e-4:
            return
        msg = SpeedLimit()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.percentage = False
        msg.speed_limit = limit_mps  # 0.0 restores nominal Nav2 speed limit
        self.speed_limit_pub.publish(msg)
        self.current_nav2_speed_limit = limit_mps

    def _get_effective_safety_status(self, state=None):
        """Return effective safety level for a given state (PHASE_3B is YOLO-only)."""
        if state is None:
            state = self.mission_state
        if state == 'PHASE_3B':
            return self.vision_safety_status

        severity = {'CLEAR': 0, 'CAUTION': 1, 'STOP': 2}
        if severity.get(self.vision_safety_status, 0) > severity.get(self.lidar_safety_status, 0):
            return self.vision_safety_status
        return self.lidar_safety_status

    def _trigger_safety_pause(self, reason_prefix='Este havaittu'):
        if self.mission_state in ['IDLE', 'HALTED', 'PAUSED']:
            return

        paused_from = self.mission_state
        self.get_logger().error(
            f'{reason_prefix} tilassa {paused_from} '
            f'(LiDAR: {self.lidar_safety_status}, YOLO: {self.vision_safety_status}). Automaattinen pysäytys.'
        )
        self.previous_mission_state = paused_from
        self.paused_by_safety = True
        self._cancel_auto_resume_timer()
        self._set_nav2_speed_limit(0.0)
        self.set_and_publish_state('PAUSED')

        self._cancel_active_timers_and_goals('Perutaan aktiivinen Nav2-tavoite turvapysäytyksen ajaksi...')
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
            f'Este poistunut ({self.safety_auto_resume_sec:.1f} s vapaa). '
            f'Jatketaan automaattisesti tilasta {restored_state}.'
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

        if self.mission_state == 'PAUSED' and self.paused_by_safety:
            eff_resume = self._get_effective_safety_status(self.previous_mission_state)
            if eff_resume == 'CLEAR' and self.safety_auto_resume_sec > 0.0:
                if self.auto_resume_timer is None:
                    self.get_logger().info(
                        f'Reitti vapaa. Jatketaan automaattisesti {self.safety_auto_resume_sec:.1f} s kuluttua...'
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
            self._trigger_safety_pause('Este havaittu')
        elif eff_status == 'CAUTION':
            if self.mission_state in NAV2_SPEED_LIMIT_PHASES:
                limit = self.reverse_caution_speed if self.mission_state == 'PHASE_3C' else self.speeds.caution
                if self.current_nav2_speed_limit == 0.0:
                    self.get_logger().warn(
                        f'Este varoitusalueella tilassa {self.mission_state} '
                        f'(LiDAR: {self.lidar_safety_status}, YOLO: {self.vision_safety_status}). '
                        f'Rajoitetaan Nav2-nopeus {limit:.2f} m/s.'
                    )
                self._set_nav2_speed_limit(limit)
            elif self.mission_state in ('PHASE_2', 'PHASE_3C') and prev_status != 'CAUTION':
                self.get_logger().warn(
                    f'Este varoitusalueella (LiDAR: {self.lidar_safety_status}, YOLO: {self.vision_safety_status}). Hidastetaan.'
                )
        elif self.mission_state in NAV2_SPEED_LIMIT_PHASES:
            self._set_nav2_speed_limit(0.0)

    def set_and_publish_state(self, new_state: str):
        self.mission_state = new_state
        msg = String()
        msg.data = new_state
        self.state_pub.publish(msg)

        desc = STATE_DESCRIPTIONS.get(new_state, new_state)
        self.get_logger().info(f'Nykyinen tila: {desc} ')

        if new_state in NAV2_SPEED_LIMIT_PHASES:
            eff = self._get_effective_safety_status(new_state)
            limit = self.reverse_caution_speed if new_state == 'PHASE_3C' else self.speeds.caution
            self._set_nav2_speed_limit(limit if eff == 'CAUTION' else 0.0)
        else:
            self._set_nav2_speed_limit(0.0)

    def _publish_coverage(self):
        pct_msg = Float32()
        pct_msg.data = float(self.coverage.completion_percent())
        self.coverage_percent_pub.publish(pct_msg)

        grid_msg = OccupancyGrid()
        grid_msg.header.stamp = self.get_clock().now().to_msg()
        grid_msg.header.frame_id = 'map'
        grid_msg.info.resolution = self.coverage.resolution
        grid_msg.info.width = self.coverage.width_cells
        grid_msg.info.height = self.coverage.height_cells
        grid_msg.info.origin.position.x = float(self.coverage.origin_x)
        grid_msg.info.origin.position.y = float(self.coverage.origin_y)
        grid_msg.data = self.coverage.grid_data_list()
        self.coverage_pub.publish(grid_msg)

    def coverage_reset(self):
        self.coverage.reset()
        self._publish_coverage()

    def _publish_path_msg(self, publisher, px, py, reverse: bool = False):
        path_msg = Path()
        path_msg.header.frame_id = 'map'
        path_msg.header.stamp = self.get_clock().now().to_msg()
        yaw_offset = math.pi if reverse else 0.0
        for i in range(len(px) - 1):
            p = PoseStamped()
            p.header = path_msg.header
            p.pose.position.x = float(px[i])
            p.pose.position.y = float(py[i])
            tangent = math.atan2(py[i + 1] - py[i], px[i + 1] - px[i])
            p.pose.orientation = yaw_to_quat(normalize_angle(tangent + yaw_offset))
            path_msg.poses.append(p)
        if len(px) > 0:
            last_p = PoseStamped()
            last_p.header = path_msg.header
            last_p.pose.position.x = float(px[-1])
            last_p.pose.position.y = float(py[-1])
            last_p.pose.orientation = (
                path_msg.poses[-1].pose.orientation if path_msg.poses else yaw_to_quat(0.0)
            )
            path_msg.poses.append(last_p)
        publisher.publish(path_msg)

    def _send_nav_goal(self, x: float, y: float, yaw: float, on_result, on_reject=None, label: str = ''):
        self.nav_goal_seq += 1
        seq = self.nav_goal_seq

        goal_msg = NavigateToPose.Goal()
        goal_msg.pose.header.frame_id = 'map'
        goal_msg.pose.header.stamp = self.get_clock().now().to_msg()
        goal_msg.pose.pose.position.x = float(x)
        goal_msg.pose.pose.position.y = float(y)
        goal_msg.pose.pose.orientation = yaw_to_quat(yaw)

        def _on_response(future):
            goal_handle = future.result()
            if not goal_handle.accepted:
                self.get_logger().error(f'{label} goal rejected by Nav2!')
                if on_reject is not None:
                    on_reject()
                return
            if seq != self.nav_goal_seq or self.mission_state in ['PAUSED', 'HALTED']:
                goal_handle.cancel_goal_async()
                return
            self.nav_goal_handle = goal_handle
            goal_handle.get_result_async().add_done_callback(_on_done)

        def _on_done(future):
            self.nav_goal_handle = None
            if seq != self.nav_goal_seq or self.mission_state in ['PAUSED', 'HALTED']:
                return
            on_result(future.result())

        self._nav_to_pose_client.send_goal_async(goal_msg).add_done_callback(_on_response)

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

        def _on_reject():
            self.is_running = False
            self.set_and_publish_state('IDLE')

        def _on_result(result):
            if result.status == GoalStatus.STATUS_SUCCEEDED:
                pose = self._get_map_pose()
                if pose is not None:
                    rx, ry, ryaw = pose
                    dyaw = normalize_angle(self.phase1_wall_yaw - ryaw)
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

        self._send_nav_goal(
            self.phase1_wall_x, self.phase1_wall_y, self.phase1_wall_yaw,
            on_result=_on_result, on_reject=_on_reject, label='Phase 1A',
        )

    # ============================================================
    # PHASE 2: RESURFACING (PURE PURSUIT + COVERAGE TRACKER)
    # ============================================================
    def start_phase_2_resurfacing(self):
        self.get_logger().info('Vaihe 2: Jäänajo aloitettu...')
        pose = self._get_map_pose()
        start_xy = (pose[0], pose[1]) if pose is not None else (self.phase1_wall_x, self.phase1_wall_y)
        px, py, pv = generate_resurfacing_path(start_pose_xy=start_xy, rink=self.rink, speeds=self.speeds)

        # Publish full Phase 2 path for RViz and path-tracking evaluation
        self._publish_path_msg(self.rviz_path_pub, px, py, reverse=False)

        now_sec = self.get_clock().now().nanoseconds * 1e-9
        self.pursuit.set_path(px, py, pv, initial_speed=self.last_odom_vx, now_sec=now_sec, reverse=False)
        self.set_and_publish_state('PHASE_2')

    def odom_callback(self, msg):
        self.last_odom_vx = float(msg.twist.twist.linear.x)

        if self.mission_state == 'PHASE_2':
            self._step_phase2_pursuit()
        elif self.mission_state == 'PHASE_3C' and not self.phase3c_reversed:
            self._step_phase3c_reverse()

    def _step_phase2_pursuit(self):
        if self._get_effective_safety_status('PHASE_2') == 'STOP':
            self._trigger_safety_pause('Turvalukko')
            return

        pose = self._get_map_pose()
        if pose is None:
            return
        rx, ry, ryaw = pose

        # Paint conditioner coverage only when blade is actually lowered
        blade_down = (
            self.conditioner_joint_pos is None
            or self.conditioner_joint_pos >= self.conditioner_down_threshold
        )
        if blade_down:
            self.coverage.paint_conditioner(rx, ry, ryaw)

        self.coverage_update_counter += 1
        if self.coverage_update_counter % 10 == 0:
            self._publish_coverage()

        speed_cap = self.speeds.caution if self.current_safety_status == 'CAUTION' else None
        now_sec = self.get_clock().now().nanoseconds * 1e-9
        finished, linear_x, angular_z = self.pursuit.compute_command(
            rx, ry, ryaw, now_sec=now_sec, speed_cap=speed_cap
        )

        if finished:
            self.publish_zero_velocity()
            self.get_logger().info('Jäänajo valmis. Ajetaan pois jäältä')
            self.start_exit_maneuver_3a()
            return

        twist = Twist()
        twist.linear.x = linear_x
        twist.angular.z = angular_z
        self.cmd_vel_pub.publish(twist)

    def _step_phase3c_reverse(self):
        if self._get_effective_safety_status('PHASE_3C') == 'STOP':
            self._trigger_safety_pause('Turvalukko')
            return

        pose = self._get_map_pose()
        if pose is None:
            return
        rx, ry, ryaw = pose

        speed_cap = self.reverse_caution_speed if self.current_safety_status == 'CAUTION' else None
        now_sec = self.get_clock().now().nanoseconds * 1e-9
        finished, linear_x, angular_z = self.pursuit.compute_command(
            rx, ry, ryaw, now_sec=now_sec, speed_cap=speed_cap
        )

        if finished:
            self.phase3c_reversed = True
            self.publish_zero_velocity()
            self.get_logger().info('Peruutettu pois lumikasalta. Pysähdytään hetkeksi ennen talliin ajoa...')
            if self.delay_timer is not None:
                self.delay_timer.cancel()
            self.delay_timer = self.create_timer(1.0, self._start_garage_park_after_stop)
            return

        twist = Twist()
        twist.linear.x = linear_x
        twist.angular.z = angular_z
        self.cmd_vel_pub.publish(twist)

    # ============================================================
    # PHASE 3A: DIRECT APPROACH TO SNOW PIT STAGING POSE
    # ============================================================
    def start_exit_maneuver_3a(self):
        self.get_logger().info(
            f'Vaihe 3A: Ajetaan suoraan lumentyhjäyspaikan lähestymispisteeseen ({self.staging_x:.2f}, {self.staging_y:.2f})'
        )
        self.phase3b_unloading = False
        self.phase3c_reversed = False
        self.set_and_publish_state('PHASE_3A')

        def _on_result(result):
            if result.status == GoalStatus.STATUS_SUCCEEDED:
                pose = self._get_map_pose()
                if pose is not None:
                    self.get_logger().info(
                        f'Vaihe 3A valmis ({pose[0]:.2f}, {pose[1]:.2f}, yaw={pose[2]:.2f}). '
                        'Aloitetaan dynaaminen lumikasan tunnistus...'
                    )
                self.start_phase_3b_docking()
            else:
                self.get_logger().error(f'Vaihe 3A epäonnistui (status: {result.status})')

        self._send_nav_goal(
            self.staging_x, self.staging_y, self.staging_yaw,
            on_result=_on_result, label='Phase 3A',
        )

    # ============================================================
    # PHASE 3B: SNOWPILE DETECTION, DOCKING & UNLOADING
    # ============================================================
    def map_callback(self, msg):
        grid = np.asarray(msg.data, dtype=np.int8).reshape((int(msg.info.height), int(msg.info.width)))
        self.snowpile.set_static_map(
            grid,
            resolution=float(msg.info.resolution),
            origin_x=float(msg.info.origin.position.x),
            origin_y=float(msg.info.origin.position.y),
        )
        self.get_logger().info(
            f'Loaded static map ({msg.info.width}x{msg.info.height} @ {msg.info.resolution:.3f} m) '
            f'with {self.snowpile_cfg.wall_subtraction_margin:.2f} m wall subtraction mask.'
        )

    def _publish_pile_marker(self, front_x: float, center_y: float):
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

    def start_phase_3b_docking(self):
        self.phase3b_unloading = False
        self.snowpile.reset()
        self.set_and_publish_state('PHASE_3B')

    def scan_callback(self, msg):
        if self.mission_state != 'PHASE_3B' or self.phase3b_unloading:
            return

        pose = self._get_map_pose()
        if pose is None:
            return
        rx, ry, ryaw = pose

        res = self.snowpile.process_scan(
            ranges=msg.ranges,
            angle_min=msg.angle_min,
            angle_increment=msg.angle_increment,
            range_min=msg.range_min,
            range_max=msg.range_max,
            rx=rx,
            ry=ry,
            ryaw=ryaw,
        )

        if res.front_x is not None and res.center_y is not None:
            self._publish_pile_marker(res.front_x, res.center_y)

        if res.newly_locked and res.front_x is not None:
            self.get_logger().info(
                f'Lumikasa tunnistettu (leveys={res.span:.2f} m, karkeus={res.roughness:.3f} m, '
                f'pts={res.cluster_points}) base_link ({res.front_x:.2f}, {res.center_y:+.2f}), '
                f'etäisyys={res.clearance:.2f} m'
            )

        if res.action == 'CREEP':
            twist = Twist()
            twist.linear.x = res.linear_x
            twist.angular.z = res.angular_z
            self.cmd_vel_pub.publish(twist)
        elif res.action == 'DOCKED':
            self.publish_zero_velocity()
            self.get_logger().info(
                f'Vaihe 3B valmis (etäisyys {res.clearance:.2f} m, sivupoikkeama {res.center_y:+.2f} m). '
                'Tyhjennetään lumisäiliötä...'
            )
            self._begin_snow_unload()
        elif res.action == 'FALLBACK_Y':
            self.publish_zero_velocity()
            self.get_logger().warn(f'Saavutettu vararaja (Y={ry:.2f} m) — tyhjennetään tähän.')
            self._begin_snow_unload()
        elif res.action == 'NO_NOVEL_POINTS':
            self.publish_zero_velocity()
            self.get_logger().warn('Lumikasaa ei havaittu ROI-alueella — tyhjennetään lähestymispisteessä.')
            self._begin_snow_unload()
        elif res.action == 'INVALID_CLUSTERS':
            self.publish_zero_velocity()
            self.get_logger().warn('Havaitut pisteet eivät täyttäneet lumikasan kriteerejä — tyhjennetään.')
            self._begin_snow_unload()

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
    # PHASE 3C: CLOSED-LOOP REVERSE ARC OUT OF SNOW PIT
    # ============================================================
    def start_exit_maneuver_3c(self):
        pose = self._get_map_pose()
        start_x, start_y = (pose[0], pose[1]) if pose is not None else (self.staging_x, -21.0)
        px, py, pv = generate_snowpit_reverse_path(
            start_x=start_x,
            start_y=start_y,
            target_x=self.reverse_x,
            target_y=self.reverse_y,
            spacing=self.rink.point_spacing,
        )
        self._publish_path_msg(self.reverse_plan_pub, px, py, reverse=True)

        self.get_logger().info(
            f'Vaihe 3C: Peruutetaan pois lumikasalta ({start_x:.2f}, {start_y:.2f}) -> '
            f'({px[-1]:.2f}, {py[-1]:.2f})'
        )
        self.phase3c_reversed = False
        now_sec = self.get_clock().now().nanoseconds * 1e-9
        self.pursuit.set_path(px, py, pv, initial_speed=0.0, now_sec=now_sec, reverse=True)
        self.set_and_publish_state('PHASE_3C')

    def _start_garage_park_after_stop(self):
        if self.delay_timer is not None:
            self.delay_timer.cancel()
            self.delay_timer = None
        if self.mission_state in ['PAUSED', 'HALTED']:
            return
        self.start_exit_maneuver_3d()

    # ============================================================
    # PHASE 3D: FINAL FORWARD PARK IN GARAGE
    # ============================================================
    def start_exit_maneuver_3d(self):
        self.get_logger().info('Vaihe 3D: Ajetaan takaisin talliin')
        self.set_and_publish_state('PHASE_3D')

        def _on_result(result):
            if result.status == GoalStatus.STATUS_SUCCEEDED:
                self.publish_zero_velocity()
                self.phase3b_unloading = False
                self.phase3c_reversed = False
                self.set_and_publish_state('IDLE')
                self.is_running = False
                self.get_logger().info('Vaihe 3D valmis. Jää on ajettu ja jääkone tallissa')
                self.coverage_reset()
            else:
                self.get_logger().error(f'Vaihe 3D epäonnistui (status: {result.status})')

        self._send_nav_goal(
            self.garage_x, self.garage_y, self.garage_yaw,
            on_result=_on_result, label='Phase 3D',
        )


def main(args=None):
    rclpy.init(args=args)
    client = ZamboniMasterNode()
    try:
        rclpy.spin(client)
    except KeyboardInterrupt:
        client.publish_zero_velocity()
    finally:
        client.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == '__main__':
    main()
