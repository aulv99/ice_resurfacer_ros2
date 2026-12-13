#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from std_msgs.msg import String
from cv_bridge import CvBridge
import cv2
from ultralytics import YOLO


class YoloVisionNode(Node):
    def __init__(self):
        super().__init__('vision_node')

        self.get_logger().info("Ladataan YOLOv8-mallia... (Tämä saattaa kestää hetken ensimmäisellä kerralla)")

        # Load the YOLOv8 nano model (fastest, best for CPU/Edge processing)
        self.model = YOLO('yolov8n.pt')
        self.bridge = CvBridge()

        # --- Detection & Safety Tuning Parameters ---
        self.declare_parameter('conf_threshold', 0.50)
        self.declare_parameter('caution_height_ratio', 0.16)
        self.declare_parameter('stop_height_ratio', 0.33)
        self.declare_parameter('roi_x_min', 0.10)
        self.declare_parameter('roi_x_max', 0.90)
        self.declare_parameter('debounce_frames', 2)
        self.declare_parameter('hold_duration_sec', 0.8)

        self.conf_threshold = float(self.get_parameter('conf_threshold').value)
        self.caution_height_ratio = float(self.get_parameter('caution_height_ratio').value)
        self.stop_height_ratio = float(self.get_parameter('stop_height_ratio').value)
        self.roi_x_min = float(self.get_parameter('roi_x_min').value)
        self.roi_x_max = float(self.get_parameter('roi_x_max').value)
        self.debounce_frames = int(self.get_parameter('debounce_frames').value)
        self.hold_duration_sec = float(self.get_parameter('hold_duration_sec').value)

        # --- State Tracking ---
        self.current_status = 'CLEAR'
        self.stop_frames = 0
        self.caution_frames = 0
        self.last_stop_time = None
        self.last_caution_time = None

        # Subscribe to the raw Gazebo camera stream
        self.image_sub = self.create_subscription(
            Image,
            '/camera/image_raw',
            self.image_callback,
            10
        )

        # Publishers
        self.annotated_pub = self.create_publisher(Image, '/camera/image_annotated', 10)
        self.vision_safety_pub = self.create_publisher(String, '/vision_safety', 10)

        self.get_logger().info("YOLO-konenäkö aktivoitu! Odotetaan kuvaa...")

    def publish_vision_status(self, new_status):
        if self.current_status != new_status:
            self.current_status = new_status
            msg = String()
            msg.data = new_status
            self.vision_safety_pub.publish(msg)

            if new_status == 'STOP':
                self.get_logger().error("Vision Safety: STOP (Ihminen erittäin lähellä)")
            elif new_status == 'CAUTION':
                self.get_logger().warn("Vision Safety: CAUTION (Ihminen näkökentässä)")
            else:
                self.get_logger().info("Vision Safety: CLEAR")

    def image_callback(self, msg):
        try:
            # 1. Convert ROS Image message to OpenCV format
            cv_image = self.bridge.imgmsg_to_cv2(msg, desired_encoding='bgr8')
            img_h, img_w = cv_image.shape[:2]

            # 2. Run YOLOv8 Inference
            results = self.model(cv_image, verbose=False)
            annotated_frame = results[0].plot()

            # 3. Evaluate 'person' detections inside the horizontal ROI
            max_person_height_ratio = 0.0
            for box in results[0].boxes:
                class_id = int(box.cls[0])
                class_name = self.model.names[class_id]
                conf = float(box.conf[0])

                if class_name != 'person' or conf < self.conf_threshold:
                    continue

                x1, y1, x2, y2 = map(float, box.xyxy[0])
                x_center_norm = ((x1 + x2) / 2.0) / img_w
                height_ratio = (y2 - y1) / img_h

                if self.roi_x_min <= x_center_norm <= self.roi_x_max:
                    max_person_height_ratio = max(max_person_height_ratio, height_ratio)

            # 4. Classify raw frame status
            if max_person_height_ratio >= self.stop_height_ratio:
                raw_status = 'STOP'
            elif max_person_height_ratio >= self.caution_height_ratio:
                raw_status = 'CAUTION'
            else:
                raw_status = 'CLEAR'

            # 5. Debounce & hold timer (uses ROS clock for sim-time compatibility)
            now = self.get_clock().now()

            if raw_status == 'STOP':
                self.stop_frames += 1
                self.caution_frames += 1
                if self.stop_frames >= self.debounce_frames:
                    self.last_stop_time = now
                    self.last_caution_time = now
            elif raw_status == 'CAUTION':
                self.stop_frames = 0
                self.caution_frames += 1
                if self.caution_frames >= self.debounce_frames:
                    self.last_caution_time = now
            else:
                self.stop_frames = 0
                self.caution_frames = 0

            stop_active = (
                self.last_stop_time is not None
                and 0.0 <= (now - self.last_stop_time).nanoseconds / 1e9 <= self.hold_duration_sec
            )
            caution_active = (
                self.last_caution_time is not None
                and 0.0 <= (now - self.last_caution_time).nanoseconds / 1e9 <= self.hold_duration_sec
            )

            if stop_active:
                effective_status = 'STOP'
            elif caution_active:
                effective_status = 'CAUTION'
            else:
                effective_status = 'CLEAR'

            self.publish_vision_status(effective_status)

            # 6. Draw ROI guide lines & status HUD for easy threshold tuning
            x_left = int(self.roi_x_min * img_w)
            x_right = int(self.roi_x_max * img_w)
            cv2.line(annotated_frame, (x_left, 0), (x_left, img_h), (200, 200, 200), 1)
            cv2.line(annotated_frame, (x_right, 0), (x_right, img_h), (200, 200, 200), 1)

            hud_colors = {
                'CLEAR': (0, 200, 0),
                'CAUTION': (0, 200, 255),
                'STOP': (0, 0, 255),
            }
            hud_text = f"VISION: {effective_status} | Person H: {max_person_height_ratio * 100:.0f}%"
            cv2.putText(
                annotated_frame,
                hud_text,
                (15, 30),
                cv2.FONT_HERSHEY_SIMPLEX,
                0.7,
                hud_colors[effective_status],
                2,
                cv2.LINE_AA,
            )

            # 7. Publish annotated image to RViz / Web UI
            annotated_msg = self.bridge.cv2_to_imgmsg(annotated_frame, encoding='bgr8')
            annotated_msg.header = msg.header
            self.annotated_pub.publish(annotated_msg)

        except Exception as e:
            self.get_logger().error(f"Virhe kuvan käsittelyssä: {e}")


def main(args=None):
    rclpy.init(args=args)
    node = YoloVisionNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()