"""
ros2 run your_pkg d435i_yolo_node --ros-args \
  -p model_path:=/path/to/retrained_yolov8n_or_s_640.pt \
  -p imgsz:=640 \
  -p conf:=0.4 \
  -p stream_fps:=15 \
  -p half:=true \
"""

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import Image
from cv_bridge import CvBridge
from pathlib import Path

import cv2
import numpy as np
import torch
import pyrealsense2 as rs
from ultralytics import YOLO


class D435iYoloNode(Node):
    def __init__(self):
        super().__init__('unitree_d435i')
        self.device = 0 if torch.cuda.is_available() else 'cpu'

        # ---- Parameters (override via launch / ros2 run --ros-args) ----
        self.model_path = self.declare_parameter('model_path', './models/taco_yolov8s.pt').value    # update after retrain
        self.imgsz = self.declare_parameter('imgsz', 640).value                                     # match retrained size (320/416/640 recommended)
        self.conf = self.declare_parameter('conf', 0.35).value                                      # slightly higher than 0.25 -> fewer weak boxes
        self.half = self.declare_parameter('half', True).value and self.device != 'cpu'             # FP16 when GPU available -> big win on Jetson/Orin
        self.width = self.declare_parameter('stream_width', 640).value
        self.height = self.declare_parameter('stream_height', 480).value
        self.fps = self.declare_parameter('stream_fps', 15).value                                   # 15 FPS is often the sweet spot on embedded
        self.publish_color_img = self.declare_parameter('publish_color_img', True).value
        self.publish_annotated = self.declare_parameter('publish_annotated', True).value

        # ---- RealSense pipeline (color only) ----
        self.pipeline = rs.pipeline()
        self.config = rs.config()
        self.config.enable_stream(rs.stream.color, self.width, self.height, rs.format.bgr8, self.fps)
        # Optional: add depth later only if you really need it
        # config.enable_stream(rs.stream.depth, width, height, rs.format.z16, fps)

        try:
            self.pipeline.start(self.config)
            self.get_logger().info(f'RealSense started: {self.width}x{self.height}@{self.fps} color')
        except Exception as e:
            self.get_logger().error(f'Failed to start RealSense: {e}')
            raise

        # ---- YOLO ----
        self.model_file = Path(self.model_path)
        if not self.model_file.exists():
            self.get_logger().error(f'Model not found: {self.model_path}')
            raise FileNotFoundError(self.model_path)

        self.model = YOLO(str(self.model_file))
        # Warm-up (important for first-frame latency on embedded)
        self.dummy = np.zeros((self.height, self.width, 3), dtype=np.uint8)
        self.model.predict(self.dummy, imgsz=self.imgsz, device=self.device, half=self.half, verbose=False)
        self.get_logger().info(f'YOLO loaded (imgsz={self.imgsz}, device={self.device}, half={self.half})')

        # ---- ROS interfaces ----
        self.bridge = CvBridge()
        if self.publish_color_img:
            self.pub_color_img = self.create_publisher(Image, 'cam/color_img', 1)   # queue 1 -> lowest latency
        if self.publish_annotated:
            self.pub_annotated = self.create_publisher(Image, 'cam/annotated', 1)   # queue 1 -> lowest latency

        # Timer drives the loop (non-blocking for the ROS executor)
        # Match roughly the camera FPS; a bit lower is safer under load
        self.timer_period = 1.0 / max(5.0, self.fps * 0.9)
        self.timer = self.create_timer(self.timer_period, self.timer_callback)

        self.get_logger().info('D435i_yolo_node ready')

    def timer_callback(self):
        try:
            frames = self.pipeline.wait_for_frames(timeout_ms=100)
            color_frame = frames.get_color_frame()
            if not color_frame:
                return

            color_image = np.asanyarray(color_frame.get_data())

            # Inference – keep args minimal
            results = self.model.predict(
                color_image,
                conf=self.conf,
                imgsz=self.imgsz,
                device=self.device,
                half=self.half,
                verbose=False,
                # max_det=10,  # uncomment if you want a hard limit on detections
            )
            result = results[0]
            annotated = result.plot()  # BGR image with boxes

            if self.publish_color_img:
                if self.pub_color_img.get_subscription_count() > 0:
                    msg = self.bridge.cv2_to_imgmsg(color_image, encoding='bgr8')
                    msg.header.stamp = self.get_clock().now().to_msg()
                    msg.header.frame_id = 'camera_color_optical_frame'
                    self.pub_color_img.publish(msg)
            else:
                self.pub_color_img = self.create_publisher(Image, 'cam/color_img', 1)

            if self.publish_annotated:
                if self.pub_annotated.get_subscription_count() > 0:
                    msg = self.bridge.cv2_to_imgmsg(annotated, encoding='bgr8')
                    msg.header.stamp = self.get_clock().now().to_msg()
                    msg.header.frame_id = 'annotated_camera_color_optical_frame'
                    self.pub_annotated.publish(msg)
            else:
                self.pub_annotated = self.create_publisher(Image, 'cam/annotated', 1)

        except Exception as e:
            self.get_logger().warn(f'Frame processing error: {e}')

    def destroy_node(self):
        try:
            self.pipeline.stop()
        except Exception:
            pass
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = D435iYoloNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
