"""Shared binary framing for frames over UDP.

Each datagram (chunked payloads):
  magic[4]  G2JP color jpeg | G2DP depth colormap jpeg | G2DZ zlib(z16 depth)
  seq       u32 LE
  index     u16 LE
  count     u16 LE
  width     u16 LE
  height    u16 LE
  payload   bytes for this chunk

Intrinsics (single datagram, no chunks):
  magic[4]  G2IN
  fx,fy,cx,cy  f32 LE
  width,height u16 LE
"""
import struct

MAGIC_COLOR = b"G2JP"
MAGIC_DEPTH = b"G2DP"
MAGIC_DEPTH_RAW = b"G2DZ"
MAGIC_INTRINSICS = b"G2IN"
MAGIC_DETS = b"G2DT"  # edge YOLO detections JSON
HEADER_FMT = "<4sIHHHH"
HEADER_SIZE = struct.calcsize(HEADER_FMT)
INTRINSICS_FMT = "<4sffffHH"
INTRINSICS_SIZE = struct.calcsize(INTRINSICS_FMT)
DEFAULT_CHUNK = 1200

# Back-compat alias
MAGIC = MAGIC_COLOR


def pack_chunks(payload, seq, width, height, chunk_size=DEFAULT_CHUNK, magic=MAGIC_COLOR):
    if chunk_size < 64:
        chunk_size = 64
    n = max(1, (len(payload) + chunk_size - 1) // chunk_size)
    out = []
    for i in range(n):
        part = payload[i * chunk_size : (i + 1) * chunk_size]
        hdr = struct.pack(
            HEADER_FMT,
            magic,
            seq & 0xFFFFFFFF,
            i & 0xFFFF,
            n & 0xFFFF,
            width & 0xFFFF,
            height & 0xFFFF,
        )
        out.append(hdr + part)
    return out


def pack_intrinsics(fx, fy, cx, cy, width, height):
    return struct.pack(
        INTRINSICS_FMT,
        MAGIC_INTRINSICS,
        float(fx),
        float(fy),
        float(cx),
        float(cy),
        int(width) & 0xFFFF,
        int(height) & 0xFFFF,
    )


def unpack_intrinsics(datagram):
    if len(datagram) < INTRINSICS_SIZE:
        return None
    magic, fx, fy, cx, cy, width, height = struct.unpack(
        INTRINSICS_FMT, datagram[:INTRINSICS_SIZE]
    )
    if magic != MAGIC_INTRINSICS:
        return None
    return {
        "fx": float(fx),
        "fy": float(fy),
        "cx": float(cx),
        "cy": float(cy),
        "width": int(width),
        "height": int(height),
    }


class JpegReassembler(object):
    def __init__(self, magic=MAGIC_COLOR, stale_sec=1.0):
        self.magic = magic
        self.stale_sec = stale_sec
        self._buf = {}

    def push(self, datagram, now):
        if len(datagram) < HEADER_SIZE:
            return None
        magic, seq, index, count, width, height = struct.unpack(
            HEADER_FMT, datagram[:HEADER_SIZE]
        )
        if magic != self.magic or count < 1 or index >= count:
            return None
        payload = datagram[HEADER_SIZE:]
        slot = self._buf.get(seq)
        if slot is None:
            slot = {
                "count": count,
                "w": width,
                "h": height,
                "parts": {},
                "t0": now,
            }
            self._buf[seq] = slot
        slot["parts"][index] = payload
        slot["count"] = count
        slot["w"] = width
        slot["h"] = height
        self._drop_stale(now)
        if len(slot["parts"]) >= slot["count"]:
            pieces = [slot["parts"].get(i) for i in range(slot["count"])]
            if any(p is None for p in pieces):
                return None
            blob = b"".join(pieces)
            del self._buf[seq]
            return seq, width, height, blob
        return None

    def _drop_stale(self, now):
        dead = [s for s, v in self._buf.items() if now - v["t0"] > self.stale_sec]
        for s in dead:
            del self._buf[s]
