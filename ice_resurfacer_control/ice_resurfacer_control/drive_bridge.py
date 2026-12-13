#!/usr/bin/env python3
import rclpy
from rclpy.node import Node
from geometry_msgs.msg import Twist, TwistStamped

class DriveBridge(Node):
    # True 4-wheel Ackermann non-saturating limit for wheelbase=1.96m, track=1.37m, steer_limit=0.60 rad:
    # R_min = L / tan(0.60) + track / 2 = 2.865 + 0.685 = 3.55 m.
    # Clamping |wz| <= |vx| / 3.60 prevents inner-wheel saturation and the |R| < track/2 (0.685 m)
    # denominator sign flip in ackermann_steering_controller that points the front wheels in opposite directions.
    MIN_TURNING_RADIUS = 3.60
    MIN_LINEAR_SPEED_FOR_STEERING = 0.04
    FULL_STEERING_SPEED = 0.15

    def __init__(self):
        super().__init__('drive_bridge')

        self.declare_parameter('min_turning_radius', self.MIN_TURNING_RADIUS)
        self.declare_parameter('min_linear_speed_for_steering', self.MIN_LINEAR_SPEED_FOR_STEERING)
        self.declare_parameter('full_steering_speed', self.FULL_STEERING_SPEED)

        self.min_turning_radius = float(self.get_parameter('min_turning_radius').value)
        self.min_linear_speed = float(self.get_parameter('min_linear_speed_for_steering').value)
        self.full_steering_speed = float(self.get_parameter('full_steering_speed').value)

        self.subscription = self.create_subscription(
            Twist,
            '/cmd_vel', 
            self.listener_callback,
            10)
        
        self.publisher = self.create_publisher(
            TwistStamped,
            '/ackermann_steering_controller/reference',
            10)
            
        print(
            f"BRIDGE ACTIVE: Forwarding /cmd_vel -> /ackermann_steering_controller/reference "
            f"(Ackermann R_min guard={self.min_turning_radius:.2f}m)",
            flush=True,
        )

    def listener_callback(self, msg):
        vx = float(msg.linear.x)
        wz = float(msg.angular.z)

        abs_vx = abs(vx)
        if abs_vx < self.min_linear_speed:
            wz = 0.0
        else:
            # Smoothly taper steering authority near zero speed to prevent wheel twitching at gear changes/stops
            span = max(1e-3, self.full_steering_speed - self.min_linear_speed)
            scale = min(1.0, (abs_vx - self.min_linear_speed) / span)
            max_wz = (abs_vx / self.min_turning_radius) * scale
            if wz > max_wz:
                wz = max_wz
            elif wz < -max_wz:
                wz = -max_wz

        stamped = TwistStamped()
        stamped.header.stamp = self.get_clock().now().to_msg()
        stamped.header.frame_id = 'base_link'
        stamped.twist.linear.x = vx
        stamped.twist.linear.y = 0.0
        stamped.twist.linear.z = 0.0
        stamped.twist.angular.x = 0.0
        stamped.twist.angular.y = 0.0
        stamped.twist.angular.z = wz
        self.publisher.publish(stamped)

def main(args=None):
    rclpy.init(args=args)
    bridge = DriveBridge()
    try:
        rclpy.spin(bridge)
    except KeyboardInterrupt:
        pass
    bridge.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()