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
from sensor_msgs.msg import Image, CameraInfofrom geometry_msgs.msg import Pose, Point, Quaternion
from vision_msgs.msg import Detection3D, Detection3DArray, ObjectHypothesisWithPose, BoundingBox3D
from std_msgs.msg import Header
from cv_bridge import CvBridge
from pathlib import Path

import cv2
import numpy as np
import torch
import pyrealsense2 as rs
from ultralytics import YOLO

class D435iYoloNode(Node):
    def __init__(self):
        super().__init__('D435i_yolo_node')
        self.device = 0 if torch.cuda.is_available() else 'cpu'

        # ---- Parameters (override via launch / ros2 run --ros-args) ----
        self.model_path = self.declare_parameter('model_path', './models/taco_yolov8s.pt').value    # update after retrain
        self.imgsz = self.declare_parameter('imgsz', 640).value                                     # match retrained size (320/416/640 recommended)
        self.conf = self.declare_parameter('conf', 0.35).value                                      # slightly higher than 0.25 -> fewer weak boxes
        self.half = self.declare_parameter('half', True).value and self.device != 'cpu'             # FP16 when GPU available -> big win on Jetson/Orin
        self.width = self.declare_parameter('stream_width', 640).value
        self.height = self.declare_parameter('stream_height', 480).value
        self.fps = self.declare_parameter('stream_fps', 15).value  
        self.min_depth = self.declare_parameter('min_depth', 0.15).value
        self.max_depth = self.declare_parameter('max_depth', 4.0).value
        self.depth_margin = self.declare_parameter('depth_margin', 0.15).value
        self.publish_color_img = self.declare_parameter('publish_color_img', True).value
        self.publish_depth_img = self.declare_parameter('publish_depth_img', True).value
        self.publish_annotated = self.declare_parameter('publish_annotated', True).value
        self.publish_depth_color = self.declare_parameter('publish_depth_color', True).value
        self.publish_detection = self.declare_parameter('publish_detection', True).value

        # ---- RealSense pipeline (color only) ----
        self.pipeline = rs.pipeline()
        self.config = rs.config()
        self.config.enable_stream(rs.stream.color, self.width, self.height, rs.format.bgr8, self.fps)
        self.config.enable_stream(rs.stream.depth, self.width, self.height, rs.format.z16, self.fps)

        try:
            prfile = self.pipeline.start(self.config)
            self.get_logger().info(f'RealSense started: {self.width}x{self.height}@{self.fps} color')
        except Exception as e:
            self.get_logger().error(f'Failed to start RealSense: {e}')
            raise
        
        # ---- Cam ----
        color_stream = profile.get_stream(rs.stream.color)
        self.intrinsics = color_stream.as_video_stream_profile().get_intrinsics()
        self.fx = self.intrinsics.fx
        self.fy = self.intrinsics.fy
        self.cx = self.intrinsics.ppx
        self.cy = self.intrinsics.ppy
        self.get_logger().info(
            f'Intrinsics: fx={self.fx:.1f}, fy={self.fy:.1f}, cx={self.cx:.1f}, cy={self.cy:.1f}'
        )
        self.align = rs.align(rs.stream.color)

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
        # Class names (for Detection3D)
        self.class_names = self.model.names

        # ---- ROS interfaces ----
        self.bridge = CvBridge()
        # queue 1 -> lowest latency
        if self.publish_color_img:
            self.pub_color_img = self.create_publisher(Image, 'cam/color_img', 1)
        if self.publish_depth_img:
            self.pub_depth_img = self.create_publisher(Image, 'cam/depth_img', 1)
        if self.publish_annotated:
            self.pub_annotated = self.create_publisher(Image, 'cam/annotated', 1)
        if self.publish_depth_color:
            self.pub_depth_color = self.create_publisher(Image, 'cam/depth_color', 1)
        if self.publish_detection:
            self.pub_detection = self.create_publisher(Detection3DArray, 'loca/detection', 1)

        # Timer drives the loop (non-blocking for the ROS executor)
        # Match roughly the camera FPS; a bit lower is safer under load
        self.timer_period = 1.0 / max(5.0, self.fps * 0.9)
        self.timer = self.create_timer(self.timer_period, self.timer_callback)

        self.get_logger().info('D435i_yolo_node ready')
    
    def deproject(self, u: float, v: float, z: float) -> Point:
        """Pixel (u,v) + depth z (meters) → 3D point in camera optical frame."""
        x = (u - self.cx) * z / self.fx
        y = (v - self.cy) * z / self.fy
        return Point(x=float(x), y=float(y), z=float(z))
    
    def get_robust_depth(self, depth_image: np.ndarray, x1: int, y1: int, x2: int, y2: int) -> float | None:
        """
        Take median depth inside a slightly shrunk bounding box.
        Returns depth in meters or None if no valid depth.
        """
        h, w = depth_image.shape
        # Shrink box a bit to avoid background contamination
        mx = int((x2 - x1) * self.depth_margin)
        my = int((y2 - y1) * self.depth_margin)
        x1s = max(0, x1 + mx)
        y1s = max(0, y1 + my)
        x2s = min(w, x2 - mx)
        y2s = min(h, y2 - my)

        if x2s <= x1s or y2s <= y1s:
            return None

        roi = depth_image[y1s:y2s, x1s:x2s].astype(np.float32)
        # RealSense depth is in millimeters → convert to meters
        roi = roi / 1000.0

        # Keep only reasonable depths
        valid = roi[(roi > self.min_depth) & (roi < self.max_depth)]
        if valid.size < 10:          # need a minimum number of valid pixels
            return None

        return float(np.median(valid))

    def timer_callback(self):
        try:
            frames = self.pipeline.wait_for_frames(timeout_ms=100)
            color_frame = frames.get_color_frame()
            depth_frame = frames.get_depth_frame()
            if not color_frame or not depth_frame:
                return

            color_image = np.asanyarray(color_frame.get_data())
            depth_image = np.asanyarray(depth_frame.get_data())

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

            stamp = self.get_clock().now().to_msg()

            if self.publish_color_img and self.pub_color_img.get_subscription_count() > 0:
                msg = self.bridge.cv2_to_imgmsg(color_image, encoding='bgr8')
                msg.header.stamp = stamp
                msg.header.frame_id = 'camera_color_optical_frame'
                self.pub_color_img.publish(msg)

            if self.publish_depth_img and self.pub_depth_img.get_subscription_count() > 0:
                msg = self.bridge.cv2_to_imgmsg(depth_image, encoding='bgr8')
                msg.header.stamp = stamp
                msg.header.frame_id = 'camera_depth_optical_frame'
                self.pub_depth_img.publish(msg)

            if self.publish_annotated and self.pub_annotated.get_subscription_count() > 0:
                msg = self.bridge.cv2_to_imgmsg(annotated, encoding='bgr8')
                msg.header.stamp = stamp
                msg.header.frame_id = 'annotated_camera_color_optical_frame'
                self.pub_annotated.publish(msg)

            if self.publish_depth_color and self.pub_depth_color.get_subscription_count() > 0:
                depth_colormap = cv2.applyColorMap(
                    cv2.convertScaleAbs(depth_image, alpha=0.03), cv2.COLORMAP_JET
                )
                msg = self.bridge.cv2_to_imgmsg(depth_colormap, encoding='bgr8')
                msg.header.stamp = stamp
                msg.header.frame_id = 'annotated_camera_color_optical_frame'
                self.pub_depth_color.publish(msg)

            if self.publish_detection and self.pub_detection.get_subscription_count() > 0:
                det_array = Detection3DArray()
                det_array.header.stamp = stamp
                det_array.header.frame_id = 'camera_color_optical_frame'

                boxes = result.boxes
                if boxes is not None and len(boxes) > 0:
                    xyxy = boxes.xyxy.cpu().numpy()          # (N, 4)
                    confs = boxes.conf.cpu().numpy()         # (N,)
                    clss = boxes.cls.cpu().numpy().astype(int)

                    for i in range(len(boxes)):
                        x1, y1, x2, y2 = map(int, xyxy[i])
                        conf = float(confs[i])
                        cls_id = int(clss[i])
                        class_name = self.class_names.get(cls_id, str(cls_id))

                        # Robust depth
                        z = self.get_robust_depth(depth_image, x1, y1, x2, y2)
                        if z is None:
                            continue

                        # Center of the box
                        u = 0.5 * (x1 + x2)
                        v = 0.5 * (y1 + y2)
                        point = self.deproject(u, v, z)

                        # Build Detection3D
                        det = Detection3D()
                        det.header = det_array.header

                        # Hypothesis
                        hyp = ObjectHypothesisWithPose()
                        hyp.hypothesis.class_id = class_name
                        hyp.hypothesis.score = conf
                        # Pose (we only fill position; orientation is identity)
                        hyp.pose.pose.position = point
                        hyp.pose.pose.orientation = Quaternion(x=0.0, y=0.0, z=0.0, w=1.0)
                        det.results.append(hyp)

                        # Optional: fill a simple axis-aligned 3D box (size is approximate)
                        # You can improve this later with mask-based extent
                        bbox = BoundingBox3D()
                        bbox.center.position = point
                        bbox.center.orientation = Quaternion(x=0.0, y=0.0, z=0.0, w=1.0)
                        # Very rough size estimate (you can refine with depth variation)
                        bbox.size.x = 0.15
                        bbox.size.y = 0.15
                        bbox.size.z = 0.15
                        det.bbox = bbox

                        det_array.detections.append(det)

                self.pub_detection.publish(det_array)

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
