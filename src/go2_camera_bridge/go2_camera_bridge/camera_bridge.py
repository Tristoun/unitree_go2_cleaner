#!/usr/bin/env python3
"""D435i color + depth → UDP to host PC.

Color JPEG     → pc_ip:udp_port        (G2JP), default :5007
Depth colormap → pc_ip:depth_udp_port  (G2DP), off by default (viz only)
Depth raw z16  → pc_ip:depth_raw_port  (G2DZ zlib), half-res + stride by default
Intrinsics     → color dims on :5007/:5009 (G2IN), ~2 Hz
"""
import socket
import time
import zlib

import rclpy
from rclpy.node import Node

from go2_camera_bridge.udp_jpeg import (
    MAGIC_COLOR,
    MAGIC_DEPTH,
    MAGIC_DEPTH_RAW,
    pack_chunks,
    pack_intrinsics,
)


class CameraBridge(Node):
    def __init__(self):
        super().__init__("go2_camera_bridge")
        p = self.declare_parameter
        self.pc_ip = str(p("pc_ip", "10.31.59.183").value)
        self.udp_port = int(p("udp_port", 5007).value)
        self.depth_udp_port = int(p("depth_udp_port", 5008).value)
        self.depth_raw_port = int(p("depth_raw_port", 5009).value)
        self.enable_depth = bool(p("enable_depth", False).value)
        self.enable_raw_depth = bool(p("enable_raw_depth", True).value)
        self.width = int(p("width", 640).value)
        self.height = int(p("height", 480).value)
        # D435i color/depth common: 6/15/30/60 — not 10.
        self.fps = int(p("fps", 15).value)
        self.quality = int(p("jpeg_quality", 60).value)
        self.depth_quality = int(p("depth_jpeg_quality", 50).value)
        self.chunk_size = int(p("chunk_size", 1200).value)
        # Same scale as D435i_ROS.py depth colormap.
        self.depth_alpha = float(p("depth_alpha", 0.03).value)
        self.intrinsics_period = float(p("intrinsics_period", 0.5).value)
        # Bandwidth: downsample + throttle raw depth (color stays full-res).
        self.depth_raw_scale = float(p("depth_raw_scale", 0.5).value)
        self.depth_raw_stride = max(1, int(p("depth_raw_stride", 2).value))

        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.dest_color = (self.pc_ip, self.udp_port)
        self.dest_depth = (self.pc_ip, self.depth_udp_port)
        self.dest_raw = (self.pc_ip, self.depth_raw_port)
        self.seq = 0
        self.seq_depth = 0
        self.seq_raw = 0
        self._frames = 0
        self._last_log = time.monotonic()
        self._last_intrinsics = 0.0
        self.intrinsics = None  # dict fx,fy,cx,cy

        import cv2
        import numpy as np
        import pyrealsense2 as rs

        self.cv2 = cv2
        self.np = np
        self.rs = rs
        self.align = None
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
                if self.enable_depth or self.enable_raw_depth:
                    cfg.enable_stream(
                        rs.stream.depth,
                        self.width,
                        self.height,
                        rs.format.z16,
                        fps_try,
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
            self.get_logger().error("RealSense start failed: %s" % last_err)
            raise RuntimeError(last_err)

        # Color intrinsics for deprojection on the host (same as D435i_ROS.py).
        color_stream = profile.get_stream(rs.stream.color)
        intr = color_stream.as_video_stream_profile().get_intrinsics()
        self.intrinsics = {
            "fx": float(intr.fx),
            "fy": float(intr.fy),
            "cx": float(intr.ppx),
            "cy": float(intr.ppy),
        }
        self.get_logger().info(
            "Intrinsics fx=%.1f fy=%.1f cx=%.1f cy=%.1f"
            % (
                self.intrinsics["fx"],
                self.intrinsics["fy"],
                self.intrinsics["cx"],
                self.intrinsics["cy"],
            )
        )

        if self.enable_depth or self.enable_raw_depth:
            self.align = rs.align(rs.stream.color)

        period = 1.0 / max(1.0, float(self.fps))
        self.create_timer(period, self.tick)
        extra = []
        if self.enable_depth:
            extra.append("colormap → %s:%d" % (self.pc_ip, self.depth_udp_port))
        if self.enable_raw_depth:
            rw = max(1, int(round(self.width * self.depth_raw_scale)))
            rh = max(1, int(round(self.height * self.depth_raw_scale)))
            extra.append(
                "raw z16 %dx%d stride=%d → %s:%d"
                % (rw, rh, self.depth_raw_stride, self.pc_ip, self.depth_raw_port)
            )
        self.get_logger().info(
            "D435i %dx%d@%d → UDP %s:%d (jpeg q=%d)%s"
            % (
                self.width,
                self.height,
                self.fps,
                self.pc_ip,
                self.udp_port,
                self.quality,
                (" · " + " · ".join(extra)) if extra else "",
            )
        )
        self._send_intrinsics()

    def _send(self, payload, seq, dest, magic, width=None, height=None):
        w = self.width if width is None else width
        h = self.height if height is None else height
        for pkt in pack_chunks(
            payload,
            seq,
            w,
            h,
            self.chunk_size,
            magic=magic,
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
        try:
            self.sock.sendto(pkt, self.dest_raw)
            self.sock.sendto(pkt, self.dest_color)
        except OSError as exc:
            self.get_logger().warning("UDP intrinsics: %s" % exc)

    def tick(self):
        try:
            frames = self.pipeline.wait_for_frames(timeout_ms=500)
            if self.align is not None:
                frames = self.align.process(frames)
            color = frames.get_color_frame()
            if not color:
                return
            img = self.np.asanyarray(color.get_data())
            depth_img = None
            if self.enable_depth or self.enable_raw_depth:
                depth = frames.get_depth_frame()
                if depth:
                    depth_img = self.np.asanyarray(depth.get_data())
        except Exception as exc:
            self.get_logger().warning("frame: %s" % exc)
            return

        ok, buf = self.cv2.imencode(
            ".jpg", img, [int(self.cv2.IMWRITE_JPEG_QUALITY), self.quality]
        )
        if not ok:
            return
        jpeg = buf.tobytes()
        self.seq = (self.seq + 1) & 0xFFFFFFFF
        self._send(jpeg, self.seq, self.dest_color, MAGIC_COLOR)

        now = time.monotonic()
        if now - self._last_intrinsics >= self.intrinsics_period:
            self._send_intrinsics()
            self._last_intrinsics = now

        depth_jpeg_len = 0
        raw_len = 0
        if depth_img is not None:
            if self.enable_depth:
                depth_u8 = self.cv2.convertScaleAbs(depth_img, alpha=self.depth_alpha)
                depth_bgr = self.cv2.applyColorMap(depth_u8, self.cv2.COLORMAP_JET)
                ok_d, buf_d = self.cv2.imencode(
                    ".jpg",
                    depth_bgr,
                    [int(self.cv2.IMWRITE_JPEG_QUALITY), self.depth_quality],
                )
                if ok_d:
                    dj = buf_d.tobytes()
                    depth_jpeg_len = len(dj)
                    self.seq_depth = (self.seq_depth + 1) & 0xFFFFFFFF
                    self._send(dj, self.seq_depth, self.dest_depth, MAGIC_DEPTH)

            if self.enable_raw_depth and (self.seq % self.depth_raw_stride) == 0:
                # uint16 mm, optionally downscaled — header w/h = sent dims
                send_depth = depth_img
                dw, dh = int(depth_img.shape[1]), int(depth_img.shape[0])
                if abs(self.depth_raw_scale - 1.0) > 1e-6:
                    dw = max(1, int(round(self.width * self.depth_raw_scale)))
                    dh = max(1, int(round(self.height * self.depth_raw_scale)))
                    send_depth = self.cv2.resize(
                        depth_img, (dw, dh), interpolation=self.cv2.INTER_NEAREST
                    )
                raw = send_depth.astype(self.np.uint16, copy=False).tobytes()
                blob = zlib.compress(raw, 1)
                raw_len = len(blob)
                self.seq_raw = (self.seq_raw + 1) & 0xFFFFFFFF
                self._send(
                    blob,
                    self.seq_raw,
                    self.dest_raw,
                    MAGIC_DEPTH_RAW,
                    width=dw,
                    height=dh,
                )

        self._frames += 1
        if now - self._last_log >= 5.0:
            parts = ["sent %d frames · color %d B" % (self._frames, len(jpeg))]
            if self.enable_depth:
                parts.append("depth jpeg %d B" % depth_jpeg_len)
            if self.enable_raw_depth:
                parts.append("raw %d B" % raw_len)
            parts.append("seq %d" % self.seq)
            self.get_logger().info(" · ".join(parts))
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
    node = CameraBridge()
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
