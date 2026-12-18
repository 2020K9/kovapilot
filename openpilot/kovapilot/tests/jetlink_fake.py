"""KOVA kova_jetlink_1218: a tiny fake Jetson for the JetLink protocol tests (not a test file).

Speaks the pinned protocol v2 over SocketTransport (AF_UNIX) exactly as the Jetson carrot-jetlink
session does: HELLO_RESP with stateful_v2 + carrot_nav_u8_v1, ENGINE_REQ ready / need_upload,
INFER_REQ decoding (12 controls, 12+65536+47 floats or the compact u8 map form), INFER_RESP, STATE,
PING. Keeps every request for assertions. Also the fake local camera warp used by the child.
KOVA: 시험용 가짜 젯슨(프로토콜 2 그대로) + 가짜 카메라 워프.
"""
from __future__ import annotations

import json
import socket
import threading
import time

import numpy as np

from openpilot.kovapilot.models.jetlink_client import NAV_U8_FLAG, JetLinkSpec, SocketTransport
from third_party.jetlink import protocol as P


class FakeWarp:
  """Deterministic local warp stand-in: copies a few frame bytes into the (2,6,128,256) uint8 image."""

  def __init__(self, cam_w: int, cam_h: int):
    from openpilot.system.camerad.cameras.nv12_info import get_nv12_info
    stride, y_height, uv_height, _ = get_nv12_info(cam_w, cam_h)
    self.frame_copy_size = stride * (y_height + uv_height)

  def warp(self, bufs, transforms) -> np.ndarray:
    img = np.frombuffer(bufs["img"].data, dtype=np.uint8, count=self.frame_copy_size)
    big = np.frombuffer(bufs["big_img"].data, dtype=np.uint8, count=self.frame_copy_size)
    out = np.zeros((2, 6, 128, 256), dtype=np.uint8)
    out[0, 0, 0, 0] = img[0]
    out[0, 0, 0, 1] = img[-1]
    out[1, 0, 0, 0] = big[0]
    out[1, 0, 0, 1] = big[-1]
    out[0, 0, 0, 2] = int(np.asarray(transforms["img"], dtype=np.float32).sum()) & 0xFF
    return out


def make_fake_warp(cam_w: int, cam_h: int) -> FakeWarp:
  return FakeWarp(cam_w, cam_h)


class FakeJetson:
  """One fake Jetson endpoint on an AF_UNIX socket; accepts connections one at a time."""

  def __init__(self, spec_dict: dict, path: str, *, engine: str = "ready", hello_extra: dict | None = None,
               status_mode: str = "ok"):
    self.spec = JetLinkSpec.from_dict(spec_dict)
    self.spec_dict = spec_dict
    self.path = path
    self.engine = engine  # "ready" | "need_upload" | "failed"
    self.hello_extra = dict(hello_extra or {})
    self.status_mode = status_mode  # "ok" | "nan" | "status_not_ready" | "wrong_frame"
    self.requests: list[dict] = []
    self.uploads: list[bytes] = []
    self.hello_seen: list[dict] = []
    self.engine_requests: list[dict] = []
    self._stop = threading.Event()
    self._sock = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
    self._sock.bind(path)
    self._sock.listen(4)
    self._sock.settimeout(0.2)
    self._thread = threading.Thread(target=self._accept, name="fake-jetson", daemon=True)
    self._thread.start()
    self._pending_upload: dict | None = None

  def stop(self) -> None:
    self._stop.set()
    try:
      self._sock.close()
    except OSError:
      pass
    self._thread.join(5)
    try:
      import os
      os.unlink(self.path)
    except OSError:
      pass

  def _accept(self) -> None:
    while not self._stop.is_set():
      try:
        conn, _ = self._sock.accept()
      except socket.timeout:
        continue
      except OSError:
        return
      try:
        self._session(SocketTransport(conn))
      except Exception:
        pass

  def _session(self, t: SocketTransport) -> None:
    try:
      while not self._stop.is_set():
        try:
          msg = t.recv(timeout=0.5)
        except Exception as e:
          if type(e).__name__ == "LinkTimeout":
            continue
          return
        mt = msg.msg_type
        if mt == P.Msg.HELLO_REQ:
          info = json.loads(bytes(msg.payload))
          self.hello_seen.append(info)
          resp = {"protocol": P.VERSION, "stateful_v2": True, "carrot_nav_u8_v1": True, "carrot_host": "jetson",
                  "backend": "trt", "runtime_version": "1.22.0", "engine_state": "ready", "loaded": self.spec.sha256,
                  **self.hello_extra}
          t.send_json(P.Msg.HELLO_RESP, msg.seq, resp)
        elif mt == P.Msg.ENGINE_REQ:
          req = json.loads(bytes(msg.payload))
          self.engine_requests.append(req)
          if self.engine == "failed":
            t.send_json(P.Msg.ENGINE_RESP, msg.seq, {"state": "failed", "sha256": req["sha256"], "detail": "build failed", "chunk": 4 << 20})
          elif self.engine == "need_upload" and not self.uploads:
            self._pending_upload = {"sha256": req["sha256"], "nbytes": req["nbytes"], "chunks": {}}
            t.send_json(P.Msg.ENGINE_RESP, msg.seq, {"state": "need_upload", "sha256": req["sha256"], "nbytes": req["nbytes"],
                                                    "chunk": 1 << 16, "detail": "have 0"})
          else:
            t.send_json(P.Msg.ENGINE_RESP, msg.seq, {"state": "ready", "sha256": req["sha256"], "detail": "",
                                                    "chunk": 4 << 20, "spec": self.spec_dict})
        elif mt == P.Msg.UPLOAD_CHUNK:
          payload = bytes(msg.payload)
          offset = int.from_bytes(payload[:8], "little")
          self._pending_upload["chunks"][offset] = payload[8:]
        elif mt == P.Msg.UPLOAD_DONE:
          chunks = self._pending_upload["chunks"]
          data = b"".join(chunks[k] for k in sorted(chunks))
          self.uploads.append(data)
          t.send_json(P.Msg.ENGINE_RESP, msg.seq, {"state": "building", "sha256": self._pending_upload["sha256"], "detail": ""})
          time.sleep(0.02)
          t.send_json(P.Msg.ENGINE_RESP, 0, {"state": "ready", "sha256": self._pending_upload["sha256"], "detail": "",
                                            "chunk": 4 << 20, "spec": self.spec_dict})
        elif mt == P.Msg.INFER_REQ:
          self._infer(t, msg)
        elif mt == P.Msg.STATE_REQ:
          t.send_json(P.Msg.STATE_RESP, msg.seq, {"engine_state": "ready", "loaded": self.spec.sha256, "frames_served": len(self.requests)})
        elif mt == P.Msg.PING:
          t.send(P.Msg.PONG, msg.seq)
        else:
          t.send_json(P.Msg.ERROR, msg.seq, {"error": "unknown_message", "detail": str(mt)})
    finally:
      t.close()

  def _infer(self, t: SocketTransport, msg) -> None:
    payload = bytes(msg.payload)
    frame_id, flags = P.unpack_infer_req(payload)
    frame = payload[P.INFER_REQ_SIZE:]
    warped = frame[:self.spec.warped_nbytes]
    ctx = frame[self.spec.warped_nbytes:]
    spec = self.spec
    if flags & NAV_U8_FLAG:
      controls, map_at, map_n, nav_n = 12, 12, 65536, 47
      packed = np.empty(spec.packed_nelem, np.float32)
      packed[:controls] = np.frombuffer(ctx[:controls * 4], "<f4")
      packed[map_at:map_at + map_n] = np.frombuffer(ctx[controls * 4:controls * 4 + map_n], np.uint8).astype(np.float32)
      packed[map_at + map_n:] = np.frombuffer(ctx[controls * 4 + map_n:], "<f4")
      packed_len = len(ctx)
    else:
      packed = np.frombuffer(ctx, "<f4", spec.packed_nelem).copy()
      packed_len = len(ctx)
    self.requests.append({"frame_id": frame_id, "flags": flags, "warped_first": list(warped[:4]),
                          "packed_controls": packed[:12].tolist(), "packed": packed.copy(), "packed_len": packed_len,
                          "warped_len": len(warped)})
    status = P.Status.OK
    out = np.zeros(spec.output_nelem, np.float32)
    if self.status_mode == "nan":
      out[0] = float("nan")
    elif self.status_mode == "status_not_ready":
      status = P.Status.NOT_READY
    if spec.output_nelem >= 2066:
      out[2062:2066] = [float(warped[0]), float(warped[1]), float(warped[196608]), float(warped[196609])]
    t.send(P.Msg.INFER_RESP, msg.seq, (P.pack_infer_resp(frame_id, status, 100, 50, 200), out.astype("<f4").tobytes()))
