"""Python JetLink client for the Jetson (carrot-jetlink) stack, protocol v2.

KOVA kova_jetlink_1218: 2단계 젯슨 신모델 연동. The wire is the upstream pinned Jetlink v2
(`third_party/jetlink/protocol.py`, copied from 2020K9/carrotpilot `rust`), and the server is the
carrot-jetlink service already installed on the Jetson (`tools/jetlink/server.py`,
`third_party/jetlink/jetlink/server/session.py`):

- HELLO_REQ {@code {"client":{"nonce","name"}}} -> HELLO_RESP (protocol 2, stateful_v2, carrot_nav_u8_v1)
- ENGINE_REQ {sha256, nbytes, frame_skip} -> ENGINE_RESP {state, spec, chunk} / UPLOAD_CHUNK + UPLOAD_DONE
- INFER_REQ: payload {@code <u32 frame_id, u32 flags>} + warped uint8 (2,6,128,256) + packed float32:
    - no navigation: 12 floats (desire 8 + traffic_convention 2 + action_t 2)
    - navigation: 12 floats + nav_map (256x256 floats) + navigation (47 floats), or, with the
      negotiated carrot_nav_u8_v1 codec (flag 1<<3), 12 floats + 65536 map bytes + 47 floats
  -> INFER_RESP: {@code <u32 frame_id, u32 status, u32 gpu_us, u32 queue_us, u32 total_us>} + outputs float32
- STATE_REQ/STATE_RESP, PING/PONG, ERROR = json

This module adds the stateful + navigation model spec validation and the compact map codec the
vendored pinned `third_party/jetlink/spec.py` does not yet carry, so the four Jetson models
(N16 KR v9 / T6w5, LS2 Nav v2 A0, Springbok, Scarab) run without changing the Jetson side.
KOVA: 젯슨 carrot-jetlink와 말하는 파이썬 쪽. 프로토콜 2 그대로, 상태유지·내비 입력 모델까지.
"""
from __future__ import annotations

import json
import logging
import re
import secrets
import socket
import struct
import sys
import time
from collections.abc import Callable
from dataclasses import dataclass
from pathlib import Path

import numpy as np

from third_party.jetlink import protocol as P
from third_party.jetlink.transport.base import LinkError, LinkTimeout, Message, StreamTransport, Transport

log = logging.getLogger("kova.jetlink")

FRAME_TIMEOUT = 3.0  # a stalled frame past this abandons the link (chestnut's wait timeout, as upstream)
NAV_MAP_PIXELS = 256 * 256
NAVIGATION_FLOATS = 47
NAV_U8_FLAG = 1 << 3  # carrot_nav_u8_v1: u8 map pixels in the packed context (packed_codec.FLAG)
NAV_U8_CAPABILITY = "carrot_nav_u8_v1"
_SHA256 = re.compile(r"[0-9a-f]{64}")
_MAX_SHAPE_ELEMENTS = 32 << 20
_STATE_EXCLUDED_INPUTS = {"new_img", "desire", "traffic_convention", "action_t", "nav_map", "navigation"}


class EngineMissing(LinkError):
  """The Jetson has no engine for this model and no ONNX file is available to upload."""


def _prod(shape) -> int:
  total = 1
  for value in shape:
    total *= int(value)
  return total


def _is_shape(value) -> bool:
  return isinstance(value, (tuple, list)) and len(value) > 0 and all(type(v) is int and v > 0 for v in value)


@dataclass(frozen=True)
class JetLinkSpec:
  """The model contract both ends agree on (the shape of the Jetson ENGINE_RESP "spec")."""
  sha256: str
  nbytes: int
  frame_skip: int
  checkpoint: str | None
  input_shapes: dict[str, tuple[int, ...]]
  output_shapes: dict[str, tuple[int, ...]]
  output_slices: dict[str, slice]

  @property
  def stateful(self) -> bool:
    return "new_img" in self.input_shapes

  @property
  def navigation(self) -> bool:
    return "nav_map" in self.input_shapes or "navigation" in self.input_shapes

  @property
  def state_pairs(self) -> dict[str, str]:
    return {name: f"next_{name}" for name in self.input_shapes
            if name not in _STATE_EXCLUDED_INPUTS and f"next_{name}" in self.output_shapes}

  @property
  def warped_shape(self) -> tuple[int, ...]:
    return tuple(self.input_shapes["new_img"])

  @property
  def warped_nbytes(self) -> int:
    return _prod(self.warped_shape)

  @property
  def packed_shapes(self) -> dict[str, tuple[int, ...]]:
    """Order of the flat float32 packed context: controls first, then the navigation inputs."""
    if not self.stateful:
      raise LinkError("JetLink models in kovapilot are stateful (new_img); queued graphs are not used")
    shapes: dict[str, tuple[int, ...]] = {
      "desire": (_prod(self.input_shapes["desire"]),),
      "traffic_convention": (_prod(self.input_shapes["traffic_convention"]),),
      "action_t": (_prod(self.input_shapes["action_t"]),),
    }
    if self.navigation:
      shapes["nav_map"] = (_prod(self.input_shapes["nav_map"]),)
      shapes["navigation"] = (_prod(self.input_shapes["navigation"]),)
    return shapes

  @property
  def packed_layout(self) -> dict[str, slice]:
    out, offset = {}, 0
    for name, shape in self.packed_shapes.items():
      size = _prod(shape)
      out[name] = slice(offset, offset + size)
      offset += size
    return out

  @property
  def packed_nelem(self) -> int:
    return sum(_prod(s) for s in self.packed_shapes.values())

  @property
  def packed_nbytes(self) -> int:
    return self.packed_nelem * 4

  @property
  def output_nelem(self) -> int:
    return _prod(self.output_shapes["outputs"])

  @property
  def output_nbytes(self) -> int:
    return self.output_nelem * 4

  def to_dict(self) -> dict:
    return {
      "sha256": self.sha256,
      "nbytes": self.nbytes,
      "frame_skip": self.frame_skip,
      "checkpoint": self.checkpoint,
      "input_shapes": {k: list(v) for k, v in self.input_shapes.items()},
      "output_shapes": {k: list(v) for k, v in self.output_shapes.items()},
      "output_slices": {k: [v.start, v.stop] for k, v in self.output_slices.items()},
    }

  @classmethod
  def from_dict(cls, document: dict) -> "JetLinkSpec":
    if not isinstance(document, dict):
      raise ValueError("spec is not an object")
    sha = document.get("sha256")
    nbytes = document.get("nbytes")
    frame_skip = document.get("frame_skip", 4)
    checkpoint = document.get("checkpoint")
    inputs = document.get("input_shapes")
    outputs = document.get("output_shapes")
    slices = document.get("output_slices")
    if not isinstance(sha, str) or _SHA256.fullmatch(sha) is None:
      raise ValueError("spec sha256")
    if type(nbytes) is not int or not 0 < nbytes <= (4 << 30):
      raise ValueError("spec nbytes")
    if type(frame_skip) is not int or frame_skip != 4:
      raise ValueError("spec frame_skip")
    if checkpoint is not None and not isinstance(checkpoint, str):
      raise ValueError("spec checkpoint")
    if not isinstance(inputs, dict) or not isinstance(outputs, dict) or not isinstance(slices, dict):
      raise ValueError("spec shapes")
    input_shapes, output_shapes = {}, {}
    for source, target in ((inputs, input_shapes), (outputs, output_shapes)):
      for name, shape in source.items():
        if not isinstance(name, str) or not _is_shape(shape) or _prod(shape) > _MAX_SHAPE_ELEMENTS:
          raise ValueError(f"spec shape {name}")
        target[name] = tuple(int(v) for v in shape)
    output_slices = {}
    for name, value in slices.items():
      if not isinstance(name, str) or not isinstance(value, (list, tuple)) or len(value) != 2:
        raise ValueError(f"spec slice {name}")
      start, stop = value
      if type(start) is not int or type(stop) is not int or not 0 <= start < stop:
        raise ValueError(f"spec slice {name}")
      output_slices[name] = slice(start, stop)
    spec = cls(sha, nbytes, frame_skip, checkpoint, input_shapes, output_shapes, output_slices)
    spec.validate()
    return spec

  def validate(self) -> None:
    if not self.stateful or self.warped_shape != (2, 6, 128, 256):
      raise ValueError("stateful camera input (new_img 2,6,128,256)")
    for name, expected in (("traffic_convention", (1, 2)), ("action_t", (1, 2))):
      if self.input_shapes.get(name) != expected:
        raise ValueError(f"scalar input {name}")
    desire = self.input_shapes.get("desire")
    if desire is None or _prod(desire) != 8:
      raise ValueError("desire input")
    nav_map, nav_vec = self.input_shapes.get("nav_map"), self.input_shapes.get("navigation")
    if (nav_map is None) != (nav_vec is None):
      raise ValueError("half a navigation contract")
    if nav_map is not None and (nav_map != (1, 1, 256, 256) or nav_vec != (1, 47)):
      raise ValueError("navigation inputs")
    states = [name for name in self.input_shapes if name not in _STATE_EXCLUDED_INPUTS]
    if not states:
      raise ValueError("stateful graph states")
    for name in states:
      if not name.startswith("state_") or self.output_shapes.get(f"next_{name}") != self.input_shapes[name]:
        raise ValueError(f"state pair {name}")
    if set(self.output_shapes) != {"outputs", *{f"next_{name}" for name in states}}:
      raise ValueError("graph output contract")
    outputs = self.output_shapes["outputs"]
    if len(outputs) != 2 or outputs[0] != 1 or outputs[1] > 65536:
      raise ValueError("driving output shape")
    total = self.output_nelem
    ranges = []
    for name, value in self.output_slices.items():
      if not 0 <= value.start <= value.stop <= total:
        raise ValueError(f"slice range {name}")
      ranges.append((value.start, value.stop))
    ranges.sort()
    if any(a[1] > b[0] for a, b in zip(ranges, ranges[1:], strict=False)):
      raise ValueError("overlapping output slices")
    for name, widths in (("lane_lines", (528,)), ("lane_lines_prob", (8,)), ("road_edges", (264,)),
                         ("meta", (55,)), ("desire_pred", (32,)), ("pose", (12,)), ("wide_from_device_euler", (6,)),
                         ("road_transform", (12,)), ("plan", (990, 4955)), ("lead", (144, 102)), ("lead_prob", (3,)),
                         ("desire_state", (8,))):
      value = self.output_slices.get(name)
      if value is None or (value.stop - value.start) not in widths:
        raise ValueError(f"output slice {name}")
    action = self.output_slices.get("action")
    if action is not None and (action.stop - action.start) not in (2, 4):
      raise ValueError("action output")


def load_spec_file(path: str | Path) -> JetLinkSpec:
  return JetLinkSpec.from_dict(json.loads(Path(path).read_text()))


def specs_match(a: JetLinkSpec, b: JetLinkSpec) -> bool:
  return a.to_dict() == b.to_dict()


def packed_layout(spec: JetLinkSpec) -> tuple[int, int, int, int]:
  """(controls floats, nav_map offset in floats, nav_map floats, navigation floats)."""
  layout = spec.packed_layout
  controls = layout["action_t"].stop
  if not spec.navigation:
    return controls, controls, 0, 0
  nav = layout["nav_map"]
  return controls, nav.start, nav.stop - nav.start, layout["navigation"].stop - layout["navigation"].start


def encode_packed(spec: JetLinkSpec, packed: np.ndarray, capability_nav_u8: bool) -> tuple[int, list[bytes], int]:
  """(extra flags, parts bytes, sent packed bytes). Uses the compact map codec when exact integers 0..255."""
  raw = np.asarray(packed, dtype="<f4")
  if raw.ndim != 1 or raw.size != spec.packed_nelem:
    raise LinkError(f"packed is {raw.shape}, expected ({spec.packed_nelem},)")
  if not np.isfinite(raw).all():
    raise LinkError("non-finite scalar input")
  if spec.navigation and capability_nav_u8:
    controls, map_at, map_n, nav_n = packed_layout(spec)
    if map_n == NAV_MAP_PIXELS and nav_n == NAVIGATION_FLOATS:
      pixels = raw[map_at:map_at + map_n]
      if np.all(pixels >= 0) and np.all(pixels <= 255):
        compact = pixels.astype(np.uint8)
        if np.array_equal(compact.astype(np.float32).view(np.uint32), pixels.view(np.uint32)):
          parts = [raw[:controls].tobytes(), compact.tobytes(), raw[map_at + map_n:].tobytes()]
          return NAV_U8_FLAG, parts, sum(len(p) for p in parts)
  data = raw.tobytes()
  return 0, [data], len(data)


class SocketTransport(StreamTransport):
  """AF_UNIX/TCP transport with the same framing (tests and the optional cable-network link)."""

  packet_size = 0
  tx_align = 0
  rx_align = 0
  write_chunk = 0
  read_chunk = 1 << 20

  def __init__(self, sock: socket.socket):
    super().__init__(rx_size=256 << 10)
    self.sock = sock

  @classmethod
  def connect_unix(cls, path: str, timeout: float = 5.0) -> "SocketTransport":
    sock = socket.socket(socket.AF_UNIX, socket.SOCK_STREAM)
    sock.settimeout(timeout)
    sock.connect(path)
    return cls(sock)

  @classmethod
  def connect_tcp(cls, host: str, port: int, timeout: float = 5.0) -> "SocketTransport":
    sock = socket.create_connection((host, int(port)), timeout=timeout)
    return cls(sock)

  def link_info(self) -> dict:
    return {}

  def _write(self, bufs: list[memoryview]) -> int:
    timeout = self._write_timeout()
    self.sock.settimeout(timeout)
    total = 0
    try:
      for view in bufs:
        sent = 0
        while sent < view.nbytes:
          n = self.sock.send(view[sent:])
          if n <= 0:
            raise LinkError("peer went away during send")
          sent += n
          total += n
    except socket.timeout as e:
      raise LinkError("send timed out; link abandoned") from e
    except OSError as e:
      raise LinkError(f"socket send failed: {e}") from e
    return total

  def _read_into(self, dest: memoryview, timeout: float | None) -> int:
    self.sock.settimeout(timeout)
    try:
      n = self.sock.recv_into(dest)
    except socket.timeout:
      return 0
    except BlockingIOError:
      return 0
    except OSError as e:
      raise LinkError(f"socket read failed: {e}") from e
    if n == 0:
      raise LinkError("peer closed the connection")
    return n

  def close(self) -> None:
    try:
      self.sock.close()
    except OSError:
      pass


class JetLinkClient:
  """The comma side of the Jetson link: hello, engine provisioning, frames, status."""

  def __init__(self, transport: Transport, deadline: float = FRAME_TIMEOUT, name: str | None = None):
    self.t = transport
    self.deadline = float(deadline)
    self.name = name or (Path(sys.argv[0]).stem if sys.argv else "kova")
    self.nonce = secrets.token_hex(4)
    self.seq = 0
    self.spec: JetLinkSpec | None = None
    self.hello_info: dict = {}
    self.progress_cb: Callable[[str, float, str], None] | None = None
    self.dead = False
    self.last_timings = (0, 0, 0)
    self.last_state: dict | None = None
    self._engine_state: dict | None = None
    self._should_stop: Callable[[], bool] = lambda: False
    self._infer_started_ns = 0
    self._infer_frame_id: int | None = None
    self._infer_flags = 0

  # -- plumbing ------------------------------------------------------------------------------------------------------
  def _next_seq(self) -> int:
    self.seq = (self.seq + 1) & 0xFFFFFFFF
    return self.seq

  def _dispatch(self, msg: Message) -> None:
    if msg.msg_type == P.Msg.PROGRESS:
      try:
        p = json.loads(bytes(msg.payload))
        if self.progress_cb:
          self.progress_cb(str(p.get("stage", "")), float(p.get("frac", 0.0)), str(p.get("msg", "")))
      except ValueError:
        pass
    elif msg.msg_type == P.Msg.ENGINE_RESP:
      try:
        state = json.loads(bytes(msg.payload))
      except ValueError as e:
        raise LinkError("invalid engine response") from e
      wanted = (self._engine_state or {}).get("sha256")
      if wanted is not None and state.get("sha256") not in (None, wanted):
        log.warning("ignoring engine state for another model")
      else:
        self._engine_state = state
    elif msg.msg_type == P.Msg.ERROR:
      try:
        err = json.loads(bytes(msg.payload))
      except ValueError:
        err = {}
      raise LinkError(f"server error: {err.get('error')}: {err.get('detail')}")

  def _expect(self, msg_type: int, seq: int, timeout: float | None) -> Message:
    end = None if timeout is None else time.monotonic() + timeout
    while True:
      remaining = None if end is None else end - time.monotonic()
      if remaining is not None and remaining <= 0:
        raise LinkTimeout(f"timed out waiting for message type={msg_type} seq={seq}")
      msg = self.t.recv(timeout=remaining)
      if msg.msg_type == msg_type and msg.seq == seq:
        return msg
      if msg.msg_type in (P.Msg.PROGRESS, P.Msg.ENGINE_RESP, P.Msg.ERROR):
        self._dispatch(msg)
        continue
      log.warning("discarding stale message type=%d seq=%d", msg.msg_type, msg.seq)

  # -- handshake -----------------------------------------------------------------------------------------------------
  def hello(self, timeout: float = 5.0) -> dict:
    seq = self._next_seq()
    client = {"nonce": self.nonce, "name": self.name}
    try:
      link = self.t.link_info()
    except Exception:
      link = {}
    if link:
      client["link"] = link
    self.t.send_json(P.Msg.HELLO_REQ, seq, {"client": client})
    response = json.loads(bytes(self._expect(P.Msg.HELLO_RESP, seq, timeout).payload))
    if not isinstance(response, dict):
      raise LinkError("hello response is not an object")
    selected = response.get("protocol")
    if selected != P.VERSION:
      raise LinkError(f"Jetson selected protocol {selected!r}; kova speaks protocol {P.VERSION}")
    self.hello_info = response
    return response

  def state(self, timeout: float = 2.0) -> dict:
    seq = self._next_seq()
    self.t.send_json(P.Msg.STATE_REQ, seq, {})
    return json.loads(bytes(self._expect(P.Msg.STATE_RESP, seq, timeout).payload))

  def ping(self, timeout: float = 1.0) -> float:
    seq = self._next_seq()
    t0 = time.perf_counter()
    self.t.send(P.Msg.PING, seq)
    self._expect(P.Msg.PONG, seq, timeout)
    return time.perf_counter() - t0

  # -- model provisioning --------------------------------------------------------------------------------------------
  def check_host_capability(self, spec: JetLinkSpec) -> None:
    hello = self.hello_info or {}
    if spec.stateful and hello.get("stateful_v2") is not True:
      raise LinkError("Jetson host lacks stateful_v2 support for this model")
    if spec.navigation and hello.get(NAV_U8_CAPABILITY) is not True:
      raise LinkError("Jetson host lacks carrot_nav_u8_v1 support for this navigation model")

  def ensure_engine(self, sha256: str, nbytes: int, onnx_path: str | Path | None = None,
                    frame_skip: int = 4, progress: Callable[[str, float, str], None] | None = None,
                    build_timeout: float = 900.0, should_stop: Callable[[], bool] | None = None) -> JetLinkSpec:
    if type(nbytes) is not int or nbytes <= 0:
      raise LinkError("nbytes must be positive")
    if type(frame_skip) is not int or frame_skip != 4:
      raise LinkError("frame_skip must be 4")
    self.progress_cb = progress
    self._should_stop = should_stop or (lambda: False)
    self.spec = None
    self._engine_state = None
    seq = self._next_seq()
    self.t.send_json(P.Msg.ENGINE_REQ, seq, {"sha256": sha256, "nbytes": nbytes, "frame_skip": frame_skip})
    resp = json.loads(bytes(self._expect(P.Msg.ENGINE_RESP, seq, 60.0).payload))
    if not isinstance(resp, dict):
      raise LinkError("engine response is not an object")
    self._engine_state = resp
    log.info("Jetson engine state: %s (%s)", resp.get("state"), resp.get("detail", ""))
    if resp.get("state") == "need_upload":
      if onnx_path is None:
        raise EngineMissing(f"server has no engine for {sha256[:16]} ({resp.get('detail', '')})")
      path = Path(onnx_path)
      if not path.is_file():
        raise EngineMissing(f"model file is missing: {path}")
      if path.stat().st_size != nbytes:
        raise LinkError(f"upload file is {path.stat().st_size} bytes, expected {nbytes}")
      self._upload(path, nbytes, int(resp.get("chunk") or (4 << 20)))
    self._await_ready(build_timeout)
    spec = JetLinkSpec.from_dict((self._engine_state or {}).get("spec"))
    if spec.sha256 != sha256:
      raise LinkError(f"server answered for {spec.sha256[:16]}, asked for {sha256[:16]}")
    if spec.nbytes != nbytes or spec.frame_skip != frame_skip:
      raise LinkError("server spec size or frame_skip differs from the request")
    self.spec = spec
    return spec

  def _stopped(self) -> None:
    if self._should_stop():
      raise LinkError("stopped while waiting for the engine")

  def _upload(self, path: Path, nbytes: int, chunk: int) -> None:
    sent = 0
    with open(path, "rb") as f:
      while data := f.read(chunk):
        self._stopped()
        self.t.send(P.Msg.UPLOAD_CHUNK, self._next_seq(), (sent.to_bytes(8, "little"), data))
        sent += len(data)
        if self.progress_cb:
          self.progress_cb("upload", sent / nbytes, f"{sent >> 20}/{nbytes >> 20} MB")
    seq = self._next_seq()
    self.t.send_json(P.Msg.UPLOAD_DONE, seq, {})
    resp = json.loads(bytes(self._expect(P.Msg.ENGINE_RESP, seq, 300.0).payload))
    self._engine_state = resp
    if resp.get("state") == "failed":
      raise LinkError(f"upload rejected: {resp.get('detail')}")
    if sent != nbytes:
      raise LinkError(f"uploaded {sent} bytes, expected {nbytes}")

  def _await_ready(self, timeout: float) -> None:
    end = time.monotonic() + timeout
    while True:
      state = self._engine_state or {}
      st = state.get("state")
      if st == "ready":
        if "spec" not in state:
          raise LinkError("server reported ready without a model spec")
        return
      if st == "failed":
        raise LinkError(f"engine build failed: {state.get('detail')}")
      if time.monotonic() > end:
        raise LinkTimeout(f"engine not ready after {timeout:.0f}s (state={st})")
      self._stopped()
      try:
        msg = self.t.recv(timeout=min(1.0, max(0.1, end - time.monotonic())))
      except LinkTimeout:
        continue
      self._dispatch(msg)

  # -- inference -----------------------------------------------------------------------------------------------------
  def infer_begin(self, warped, packed, frame_id: int, reset: bool = False, deadline_ns: int | None = None,
                  timeout: float | None = None) -> int:
    if self.spec is None:
      raise LinkError("ensure_engine() first")
    if self.dead:
      raise LinkError("link previously failed")
    warped_mv = memoryview(warped)
    if not warped_mv.contiguous:
      raise LinkError("warped must be contiguous")
    warped_mv = warped_mv.cast("B")
    if warped_mv.nbytes != self.spec.warped_nbytes:
      raise LinkError(f"warped is {warped_mv.nbytes} bytes, expected {self.spec.warped_nbytes}")
    if not 0 <= frame_id <= 0xFFFFFFFF:
      raise LinkError("frame_id out of range")
    if deadline_ns is None:
      budget = self.deadline if timeout is None else timeout
    else:
      budget = (deadline_ns - time.monotonic_ns()) / 1e9
      if budget <= 0:
        raise LinkTimeout("frame deadline elapsed before send")
    flags = P.Flag.RESET_QUEUES if reset else 0
    extra_flags, packed_parts, sent_bytes = encode_packed(self.spec, packed, bool(self.hello_info.get(NAV_U8_CAPABILITY)))
    flags |= extra_flags
    seq = self._next_seq()
    try:
      self._infer_started_ns = time.monotonic_ns()
      self._infer_frame_id = frame_id
      self._infer_flags = flags
      self.t.send(P.Msg.INFER_REQ, seq, (P.pack_infer_req(frame_id, flags), warped_mv, *packed_parts), timeout=budget)
    except LinkError:
      self.dead = True
      raise
    return seq

  def infer_end(self, seq: int, deadline_ns: int | None = None, timeout: float | None = None) -> np.ndarray:
    if self.spec is None:
      raise LinkError("ensure_engine() first")
    if deadline_ns is None:
      budget = self.deadline if timeout is None else timeout
      remaining = budget - (time.monotonic_ns() - self._infer_started_ns) / 1e9
    else:
      remaining = (deadline_ns - time.monotonic_ns()) / 1e9
    try:
      if remaining <= 0:
        raise LinkTimeout("frame deadline elapsed during send")
      msg = self._expect(P.Msg.INFER_RESP, seq, remaining)
    except LinkTimeout as e:
      self.dead = True
      raise LinkError(f"no answer for frame: {e}") from e
    except LinkError:
      self.dead = True
      raise
    if msg.payload.nbytes < P.INFER_RESP_SIZE:
      self.dead = True
      raise LinkError("inference response is missing its header")
    fid, status, gpu_us, queue_us, total_us = P.unpack_infer_resp(msg.payload)
    self.last_timings = (gpu_us, queue_us, total_us)
    if status != P.Status.OK:
      self.dead = True
      raise LinkError(f"inference failed: status {status} (frame {fid})")
    if fid != self._infer_frame_id:
      self.dead = True
      raise LinkError(f"inference response frame {fid}, expected {self._infer_frame_id}")
    end = P.INFER_RESP_SIZE + self.spec.output_nbytes
    if msg.payload.nbytes < end:
      self.dead = True
      raise LinkError("inference response is missing model outputs")
    if msg.payload.nbytes > end:
      if not (self._infer_flags & P.Flag.WANT_STATE):
        self.dead = True
        raise LinkError("inference response has unexpected trailing bytes")
      try:
        self.last_state = json.loads(bytes(msg.payload[end:]))
      except ValueError:
        self.last_state = None
    output = np.frombuffer(msg.payload, "<f4", self.spec.output_nelem, P.INFER_RESP_SIZE).copy()
    if not np.isfinite(output).all():
      self.dead = True
      raise LinkError("inference response contains non-finite outputs")
    return output

  def infer(self, warped, packed, frame_id: int = 0, reset: bool = False, deadline_ns: int | None = None,
            timeout: float | None = None) -> np.ndarray:
    seq = self.infer_begin(warped, packed, frame_id, reset, deadline_ns, timeout)
    return self.infer_end(seq, deadline_ns, timeout)

  def close(self) -> None:
    self.dead = True
    try:
      self.t.close()
    except Exception:
      pass
