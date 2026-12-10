#!/usr/bin/env python3
"""D435i local YOLO (imgsz=960) → UDP detections + light preview to PC.

Replaces the heavy full-frame JPEG/depth raw bridge when edge mode is on.

UDP outs (must match go2_perception host):
  G2DT  detections JSON  → pc_ip:dets_udp_port  (default :5016)
  G2JP  preview JPEG     → pc_ip:udp_port       (default :5007), low-res
  G2IN  intrinsics       → color + dets ports
"""
from __future__ import annotations

import json
import socket
import time
from pathlib import Path

import rclpy
from rclpy.node import Node

from go2_camera_bridge.udp_jpeg import (
    MAGIC_COLOR,
    pack_chunks,
    pack_intrinsics,
)

MAGIC_DETS = b"G2DT"

# TACO class names (avoid loading Ultralytics just for labels — OOM risk on Jetson).
TACO_NAMES = {
    0: "Bottle",
    1: "Bottle cap",
    2: "Can",
    3: "Carton",
    4: "Cigarette",
    5: "Cup",
    6: "Lid",
    7: "Other plastic",
    8: "Paper",
    9: "Plastic bag & wrapper",
    10: "Plastic container",
    11: "Pop tab",
    12: "Straw",
    13: "Styrofoam piece",
    14: "Unlabeled litter",
}


def _load_class_names(model_file: Path):
    """Names without Ultralytics/torch — avoids Jetson OOM at edge startup."""
    for sidecar in (
        model_file.with_suffix(".names.json"),
        model_file.parent / "taco_yolov8s.names.json",
    ):
        if sidecar.is_file():
            try:
                data = json.loads(sidecar.read_text())
                return {int(k): str(v) for k, v in data.items()}
            except Exception:
                pass
    return dict(TACO_NAMES)


class EdgeVision(Node):
    def __init__(self):
        super().__init__("go2_edge_vision")
        p = self.declare_parameter
        self.pc_ip = str(p("pc_ip", "10.31.59.183").value)
        self.udp_port = int(p("udp_port", 5007).value)
        self.dets_udp_port = int(p("dets_udp_port", 5016).value)
        self.width = int(p("width", 640).value)
        self.height = int(p("height", 480).value)
        self.fps = int(p("fps", 15).value)
        self.model_path = str(
            p(
                "model_path",
                str(Path.home() / "pfe_ws/models/taco_yolov8s.pt"),
            ).value
        )
        self.engine_path = str(
            p(
                "engine_path",
                str(Path.home() / "pfe_ws/models/taco_yolov8s_fp16.engine"),
            ).value
        )
        self.imgsz = int(p("imgsz", 960).value)
        self.conf = float(p("conf", 0.25).value)
        self.preview_enable = bool(p("preview_enable", True).value)
        self.preview_width = int(p("preview_width", 320).value)
        self.preview_height = int(p("preview_height", 240).value)
        self.preview_quality = int(p("preview_quality", 40).value)
        self.preview_stride = max(1, int(p("preview_stride", 3).value))
        self.chunk_size = int(p("chunk_size", 1400).value)
        self.intrinsics_period = float(p("intrinsics_period", 1.0).value)
        self.min_depth = float(p("min_depth", 0.25).value)
        self.max_depth = float(p("max_depth", 8.0).value)
        self.depth_margin = float(p("depth_margin", 0.15).value)
        self.frame_id = str(p("frame_id", "camera_color_optical_frame").value)
        self.infer_stride = max(1, int(p("infer_stride", 1).value))

        import cv2
        import numpy as np
        import pyrealsense2 as rs

        self.cv2 = cv2
        self.np = np
        self.rs = rs

        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.dest_preview = (self.pc_ip, self.udp_port)
        self.dest_dets = (self.pc_ip, self.dets_udp_port)
        self.seq = 0
        self.seq_dets = 0
        self._frames = 0
        self._last_log = time.monotonic()
        self._last_intrinsics = 0.0
        self.intrinsics = None
        self.backend = "torch"
        self.trt = None
        self.model = None
        self.names = {}

        model_file = Path(self.model_path)
        if not model_file.is_file():
            alt = Path.home() / "pfe_ws/src/unitree_d435i/models/taco_yolov8s.pt"
            if alt.is_file():
                model_file = alt
                self.model_path = str(alt)

        engine_path = Path(self.engine_path)
        # Prefer TensorRT engine — do NOT load Ultralytics YOLO() (OOM on Jetson).
        if engine_path.is_file():
            try:
                self.names = _load_class_names(model_file) if model_file.is_file() else dict(TACO_NAMES)
                from go2_camera_bridge.trt_yolo import TrtYolo

                self.trt = TrtYolo(
                    engine_path,
                    imgsz=self.imgsz,
                    conf=self.conf,
                    names=self.names,
                )
                self.backend = "tensorrt"
                self.device = "trt"
                self.get_logger().info(
                    "TensorRT engine %s imgsz=%d conf=%.2f"
                    % (engine_path, self.imgsz, self.conf)
                )
            except Exception as exc:
                self.get_logger().warn("TensorRT load failed (%s) — fallback torch" % exc)
                self.trt = None

        if self.trt is None:
            if not model_file.is_file():
                raise FileNotFoundError("YOLO model not found: %s" % self.model_path)
            import torch
            from ultralytics import YOLO

            self.device = 0 if torch.cuda.is_available() else "cpu"
            if self.device == "cpu":
                self.get_logger().warn(
                    "torch.cuda unavailable — YOLO on CPU (~seconds/frame). "
                    "Prefer TRT engine ~/pfe_ws/models/taco_yolov8s_fp16.engine."
                )
            self.model = YOLO(str(model_file))
            self.names = dict(self.model.names or {})
            dummy = np.zeros((self.height, self.width, 3), dtype=np.uint8)
            self.model.predict(
                dummy,
                imgsz=self.imgsz,
                device=self.device,
                conf=self.conf,
                verbose=False,
            )
            self.backend = "torch"
            self.get_logger().info(
                "YOLO %s device=%s imgsz=%d conf=%.2f"
                % (model_file, self.device, self.imgsz, self.conf)
            )
        self.pipeline = rs.pipeline()
        started = False
        last_err = None
        profile = None
        for fps_try in (self.fps, 15, 30, 6):
            try:
                cfg = rs.config()
                cfg.enable_stream(
                    rs.stream.color, self.width, self.height, rs.format.bgr8, fps_try
                )
                cfg.enable_stream(
                    rs.stream.depth, self.width, self.height, rs.format.z16, fps_try
                )
                profile = self.pipeline.start(cfg)
                self.fps = fps_try
                started = True
                break
            except Exception as exc:
                last_err = exc
                try:
                    self.pipeline.stop()
                except Exception:
                    pass
                self.pipeline = rs.pipeline()
        if not started:
            raise RuntimeError("RealSense start failed: %s" % last_err)

        self.align = rs.align(rs.stream.color)
        color_stream = profile.get_stream(rs.stream.color)
        intr = color_stream.as_video_stream_profile().get_intrinsics()
        self.intrinsics = {
            "fx": float(intr.fx),
            "fy": float(intr.fy),
            "cx": float(intr.ppx),
            "cy": float(intr.ppy),
            "width": int(self.width),
            "height": int(self.height),
        }

        period = 1.0 / max(1.0, float(self.fps))
        self.create_timer(period, self.tick)
        self._send_intrinsics()
        self.get_logger().info(
            "edge vision %dx%d@%d → dets %s:%d · preview %s:%d (stride=%d)"
            % (
                self.width,
                self.height,
                self.fps,
                self.pc_ip,
                self.dets_udp_port,
                self.pc_ip,
                self.udp_port,
                self.preview_stride,
            )
        )

    def _send(self, payload, seq, dest, magic, width, height):
        for pkt in pack_chunks(
            payload, seq, width, height, self.chunk_size, magic=magic
        ):
            try:
                self.sock.sendto(pkt, dest)
            except OSError as exc:
                self.get_logger().warning("UDP send: %s" % exc)
                break

    def _send_intrinsics(self):
        if self.intrinsics is None:
            return
        pkt = pack_intrinsics(
            self.intrinsics["fx"],
            self.intrinsics["fy"],
            self.intrinsics["cx"],
            self.intrinsics["cy"],
            self.width,
            self.height,
        )
        for dest in (self.dest_preview, self.dest_dets):
            try:
                self.sock.sendto(pkt, dest)
            except OSError as exc:
                self.get_logger().warning("UDP intrinsics: %s" % exc)

    def _robust_depth(self, depth_img, x1, y1, x2, y2):
        h, w = depth_img.shape
        mx = int((x2 - x1) * self.depth_margin)
        my = int((y2 - y1) * self.depth_margin)
        x1s = max(0, x1 + mx)
        y1s = max(0, y1 + my)
        x2s = min(w, x2 - mx)
        y2s = min(h, y2 - my)
        if x2s <= x1s or y2s <= y1s:
            return None
        roi = depth_img[y1s:y2s, x1s:x2s].astype(self.np.float32) / 1000.0
        valid = roi[(roi > self.min_depth) & (roi < self.max_depth)]
        if valid.size < 10:
            return None
        return float(self.np.median(valid))

    def _deproject(self, u, v, z):
        fx, fy = self.intrinsics["fx"], self.intrinsics["fy"]
        cx, cy = self.intrinsics["cx"], self.intrinsics["cy"]
        return {
            "x": float((u - cx) * z / fx),
            "y": float((v - cy) * z / fy),
            "z": float(z),
        }

    def tick(self):
        try:
            frames = self.pipeline.wait_for_frames(timeout_ms=500)
            frames = self.align.process(frames)
            color = frames.get_color_frame()
            depth = frames.get_depth_frame()
            if not color:
                return
            bgr = self.np.asanyarray(color.get_data())
            depth_img = self.np.asanyarray(depth.get_data()) if depth else None
        except Exception as exc:
            self.get_logger().warning("frame: %s" % exc)
            return

        self.seq = (self.seq + 1) & 0xFFFFFFFF
        now = time.monotonic()
        if now - self._last_intrinsics >= self.intrinsics_period:
            self._send_intrinsics()
            self._last_intrinsics = now

        dets = []
        annotated = bgr
        if (self.seq % self.infer_stride) == 0:
            t0 = time.monotonic()
            raw_dets = []
            if self.trt is not None:
                raw_dets = self.trt.predict(bgr)
            else:
                results = self.model.predict(
                    bgr,
                    imgsz=self.imgsz,
                    device=self.device,
                    conf=self.conf,
                    verbose=False,
                )
                if results:
                    r0 = results[0]
                    try:
                        annotated = r0.plot()
                    except Exception:
                        annotated = bgr
                    names = r0.names or self.names
                    if r0.boxes is not None:
                        for box in r0.boxes:
                            xyxy = [float(v) for v in box.xyxy[0].tolist()]
                            cls_id = (
                                int(box.cls[0].item()) if box.cls is not None else -1
                            )
                            conf = (
                                float(box.conf[0].item())
                                if box.conf is not None
                                else 0.0
                            )
                            raw_dets.append(
                                {
                                    "class_id": cls_id,
                                    "label": names.get(cls_id, str(cls_id)),
                                    "conf": conf,
                                    "xyxy": xyxy,
                                }
                            )
            infer_ms = (time.monotonic() - t0) * 1000.0
            for d in raw_dets:
                xyxy = d["xyxy"]
                x1, y1, x2, y2 = [int(v) for v in xyxy]
                entry = {
                    "class_id": d["class_id"],
                    "label": d["label"],
                    "conf": d["conf"],
                    "xyxy": xyxy,
                }
                if depth_img is not None and self.intrinsics is not None:
                    z = self._robust_depth(depth_img, x1, y1, x2, y2)
                    if z is not None:
                        u = 0.5 * (x1 + x2)
                        v = 0.5 * (y1 + y2)
                        entry["position"] = self._deproject(u, v, z)
                        entry["depth_m"] = z
                dets.append(entry)
                # draw boxes for preview when using TRT
                if self.trt is not None:
                    self.cv2.rectangle(annotated, (x1, y1), (x2, y2), (0, 255, 0), 2)
                    self.cv2.putText(
                        annotated,
                        "%s %.2f" % (entry["label"], entry["conf"]),
                        (x1, max(0, y1 - 5)),
                        self.cv2.FONT_HERSHEY_SIMPLEX,
                        0.5,
                        (0, 255, 0),
                        1,
                        self.cv2.LINE_AA,
                    )
        else:
            infer_ms = 0.0

        payload = {
            "seq": self.seq,
            "width": self.width,
            "height": self.height,
            "frame_id": self.frame_id,
            "has_depth": depth_img is not None,
            "has_intrinsics": self.intrinsics is not None,
            "imgsz": self.imgsz,
            "device": str(self.device),
            "backend": self.backend,
            "infer_ms": round(infer_ms, 1),
            "detections": dets,
        }
        raw = json.dumps(payload, separators=(",", ":")).encode("utf-8")
        self.seq_dets = (self.seq_dets + 1) & 0xFFFFFFFF
        self._send(
            raw,
            self.seq_dets,
            self.dest_dets,
            MAGIC_DETS,
            self.width,
            self.height,
        )

        if self.preview_enable and (self.seq % self.preview_stride) == 0:
            preview = self.cv2.resize(
                annotated,
                (self.preview_width, self.preview_height),
                interpolation=self.cv2.INTER_AREA,
            )
            ok, buf = self.cv2.imencode(
                ".jpg",
                preview,
                [int(self.cv2.IMWRITE_JPEG_QUALITY), self.preview_quality],
            )
            if ok:
                self._send(
                    buf.tobytes(),
                    self.seq,
                    self.dest_preview,
                    MAGIC_COLOR,
                    self.preview_width,
                    self.preview_height,
                )

        self._frames += 1
        if now - self._last_log >= 5.0:
            self.get_logger().info(
                "edge frames=%d dets=%d infer_ms=%.0f device=%s"
                % (self._frames, len(dets), infer_ms, self.device)
            )
            self._frames = 0
            self._last_log = now

    def destroy_node(self):
        try:
            self.pipeline.stop()
        except Exception:
            pass
        try:
            self.sock.close()
        except OSError:
            pass
        super().destroy_node()


def main(args=None):
    rclpy.init(args=args)
    node = EdgeVision()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
