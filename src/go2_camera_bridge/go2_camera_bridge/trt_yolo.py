"""Minimal YOLOv8 TensorRT runner using libcudart (no pycuda)."""
from __future__ import annotations

import atexit
import ctypes
from pathlib import Path

import numpy as np


class _Cuda:
    def __init__(self):
        self.lib = ctypes.CDLL("libcudart.so")
        self.lib.cudaMalloc.argtypes = [ctypes.POINTER(ctypes.c_void_p), ctypes.c_size_t]
        self.lib.cudaMalloc.restype = ctypes.c_int
        self.lib.cudaFree.argtypes = [ctypes.c_void_p]
        self.lib.cudaFree.restype = ctypes.c_int
        self.lib.cudaMemcpy.argtypes = [
            ctypes.c_void_p,
            ctypes.c_void_p,
            ctypes.c_size_t,
            ctypes.c_int,
        ]
        self.lib.cudaMemcpy.restype = ctypes.c_int
        self.lib.cudaStreamCreate.argtypes = [ctypes.POINTER(ctypes.c_void_p)]
        self.lib.cudaStreamCreate.restype = ctypes.c_int
        self.lib.cudaStreamSynchronize.argtypes = [ctypes.c_void_p]
        self.lib.cudaStreamSynchronize.restype = ctypes.c_int
        self.lib.cudaStreamDestroy.argtypes = [ctypes.c_void_p]
        self.lib.cudaStreamDestroy.restype = ctypes.c_int
        self.MemcpyHostToDevice = 1
        self.MemcpyDeviceToHost = 2

    def check(self, err, what):
        if err != 0:
            raise RuntimeError("%s failed cudaError=%d" % (what, err))

    def malloc(self, nbytes):
        ptr = ctypes.c_void_p()
        self.check(self.lib.cudaMalloc(ctypes.byref(ptr), nbytes), "cudaMalloc")
        return ptr

    def free(self, ptr):
        if ptr:
            self.lib.cudaFree(ptr)

    def memcpy_htod(self, dst, src_host, nbytes):
        self.check(
            self.lib.cudaMemcpy(
                dst, src_host.ctypes.data_as(ctypes.c_void_p), nbytes, self.MemcpyHostToDevice
            ),
            "cudaMemcpy HtoD",
        )

    def memcpy_dtoh(self, dst_host, src, nbytes):
        self.check(
            self.lib.cudaMemcpy(
                dst_host.ctypes.data_as(ctypes.c_void_p), src, nbytes, self.MemcpyDeviceToHost
            ),
            "cudaMemcpy DtoH",
        )

    def stream_create(self):
        s = ctypes.c_void_p()
        self.check(self.lib.cudaStreamCreate(ctypes.byref(s)), "cudaStreamCreate")
        return s


class TrtYolo:
    def __init__(self, engine_path, imgsz=960, conf=0.25, names=None):
        import tensorrt as trt

        self.trt = trt
        self.cuda = _Cuda()
        self.imgsz = int(imgsz)
        self.conf = float(conf)
        self.names = names or {}
        self.logger = trt.Logger(trt.Logger.WARNING)
        with open(engine_path, "rb") as f, trt.Runtime(self.logger) as runtime:
            self.engine = runtime.deserialize_cuda_engine(f.read())
        if self.engine is None:
            raise RuntimeError("Failed to load TensorRT engine: %s" % engine_path)
        self.context = self.engine.create_execution_context()
        self.stream = self.cuda.stream_create()
        self.inputs, self.outputs, self.bindings = self._allocate()
        atexit.register(self._cleanup)

    def _allocate(self):
        inputs, outputs, bindings = [], [], []
        for i in range(self.engine.num_bindings):
            shape = tuple(self.engine.get_binding_shape(i))
            dtype = self.trt.nptype(self.engine.get_binding_dtype(i))
            size = int(np.prod(shape))
            host = np.empty(size, dtype=dtype)
            device = self.cuda.malloc(host.nbytes)
            bindings.append(int(device.value))
            rec = {"host": host, "device": device, "shape": shape, "nbytes": host.nbytes}
            if self.engine.binding_is_input(i):
                inputs.append(rec)
            else:
                outputs.append(rec)
        return inputs, outputs, bindings

    def _cleanup(self):
        try:
            for rec in getattr(self, "inputs", []) + getattr(self, "outputs", []):
                self.cuda.free(rec["device"])
            if getattr(self, "stream", None):
                self.cuda.lib.cudaStreamDestroy(self.stream)
        except Exception:
            pass

    def _letterbox(self, bgr):
        import cv2

        h0, w0 = bgr.shape[:2]
        r = min(self.imgsz / h0, self.imgsz / w0)
        nw, nh = int(round(w0 * r)), int(round(h0 * r))
        img = cv2.resize(bgr, (nw, nh), interpolation=cv2.INTER_LINEAR)
        canvas = np.full((self.imgsz, self.imgsz, 3), 114, dtype=np.uint8)
        top = (self.imgsz - nh) // 2
        left = (self.imgsz - nw) // 2
        canvas[top : top + nh, left : left + nw] = img
        return canvas, r, left, top

    def predict(self, bgr):
        import cv2

        canvas, r, left, top = self._letterbox(bgr)
        rgb = cv2.cvtColor(canvas, cv2.COLOR_BGR2RGB).astype(np.float32) / 255.0
        blob = np.ascontiguousarray(np.transpose(rgb, (2, 0, 1))[None])
        np.copyto(self.inputs[0]["host"], blob.ravel())
        self.cuda.memcpy_htod(
            self.inputs[0]["device"], self.inputs[0]["host"], self.inputs[0]["nbytes"]
        )
        # execute_v2 is sync-friendly without stream bindings on older API
        ok = self.context.execute_v2(bindings=self.bindings)
        if not ok:
            raise RuntimeError("TensorRT execute_v2 failed")
        for out in self.outputs:
            self.cuda.memcpy_dtoh(out["host"], out["device"], out["nbytes"])
        out = self.outputs[0]["host"].reshape(self.outputs[0]["shape"])
        return self._decode(out, r, left, top, bgr.shape[1], bgr.shape[0])

    def _decode(self, out, r, left, top, orig_w, orig_h):
        x = np.asarray(out)
        if x.ndim == 3:
            x = x[0]
        # Ultralytics: (4+nc, N) → transpose to (N, 4+nc)
        if x.shape[0] < x.shape[1] and x.shape[0] <= 128:
            x = x.T
        if x.size == 0:
            return []
        scores = x[:, 4:]
        cls_ids = np.argmax(scores, axis=1)
        confs = scores[np.arange(scores.shape[0]), cls_ids]
        mask = confs >= self.conf
        if not np.any(mask):
            return []
        x = x[mask]
        confs = confs[mask]
        cls_ids = cls_ids[mask]
        cx, cy, bw, bh = x[:, 0], x[:, 1], x[:, 2], x[:, 3]
        x1 = (cx - bw * 0.5 - left) / r
        y1 = (cy - bh * 0.5 - top) / r
        x2 = (cx + bw * 0.5 - left) / r
        y2 = (cy + bh * 0.5 - top) / r
        x1 = np.clip(x1, 0.0, float(orig_w - 1))
        y1 = np.clip(y1, 0.0, float(orig_h - 1))
        x2 = np.clip(x2, 0.0, float(orig_w - 1))
        y2 = np.clip(y2, 0.0, float(orig_h - 1))
        order = np.argsort(-confs)
        boxes = []
        suppressed = np.zeros(order.shape[0], dtype=bool)
        xyxy = np.stack([x1, y1, x2, y2], axis=1)
        for oi, i in enumerate(order):
            if suppressed[oi]:
                continue
            box = xyxy[i]
            cid = int(cls_ids[i])
            boxes.append(
                {
                    "class_id": cid,
                    "label": self.names.get(cid, str(cid)),
                    "conf": float(confs[i]),
                    "xyxy": [float(box[0]), float(box[1]), float(box[2]), float(box[3])],
                }
            )
            if oi + 1 >= order.shape[0]:
                break
            rest = order[oi + 1 :]
            xx1 = np.maximum(box[0], xyxy[rest, 0])
            yy1 = np.maximum(box[1], xyxy[rest, 1])
            xx2 = np.minimum(box[2], xyxy[rest, 2])
            yy2 = np.minimum(box[3], xyxy[rest, 3])
            inter = np.maximum(0.0, xx2 - xx1) * np.maximum(0.0, yy2 - yy1)
            area_i = max(0.0, box[2] - box[0]) * max(0.0, box[3] - box[1])
            area_r = (
                np.maximum(0.0, xyxy[rest, 2] - xyxy[rest, 0])
                * np.maximum(0.0, xyxy[rest, 3] - xyxy[rest, 1])
            )
            iou = inter / (area_i + area_r - inter + 1e-6)
            suppressed[oi + 1 :] |= iou >= 0.45
        return boxes
