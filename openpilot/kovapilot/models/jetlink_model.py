"""Jetson (JetLink) driving model as a kovapilot big-model factory.

KOVA kova_jetlink_1218: 2단계 젯슨 신모델 연동 (A안). `big_model_worker --factory
openpilot.kovapilot.models.jetlink_model:JetLinkModelState` builds this in the big-model child
process modeld already starts for the eGPU path; the parent proxy, small model first, hand-over,
NaN hold and fallback stay as they are.

A Jetson model is chosen through the same model service (/v1/models, kovaweb): its catalog entry
has target "jetson", the verified ONNX file sits in <kova_models>/<sha256>/big_driving_tinygrad.pkl
(the library's blob file name), and active.json names its sha256. modeld asks ModelChoice.big_factory
for the factory; for a jetson target that is this class.

Each frame: warp the two cameras locally (the same compiled QCOM warp the small model uses,
`driving_warp_<w>x<h>_tinygrad.pkl`, producing (2,6,128,256) uint8), pack the scalars, send one
JetLink protocol v2 INFER_REQ to the Jetson carrot-jetlink service (uploading the ONNX first when
the Jetson cache lacks it), and parse the returned (1,18452|18467|18597) output with openpilot's
Parser. Navigation graphs get a zero 256x256 route map and 47 guidance floats for now (kovapilot has
no carrot mapsd renderer); the packed map travels in the negotiated carrot_nav_u8_v1 compact form.

KOVA: 젯슨 모델을 기존 큰 모델 자리에 꽂는 공장. 장마다 카메라를 QCOM 워프로 (2,6,128,256)로
굽고, 스칼라와 함께 젯슨 carrot-jetlink로 보내 결과를 받아 온다. 내비 입력은 아직 0으로 채운다.
"""
from __future__ import annotations

import importlib
import math
import os
import pickle
import sys
import time
from pathlib import Path

import numpy as np

from openpilot.kovapilot.models import model_library as library
from openpilot.kovapilot.models.catalog import load_catalog
from openpilot.kovapilot.models.jetlink_client import (
  NAVIGATION_FLOATS, NAV_MAP_PIXELS, JetLinkClient, JetLinkSpec, load_spec_file,
)
from openpilot.selfdrive.modeld.parse_model_outputs import Parser

# ---- timing budgets -----------------------------------------------------------------------------------------------
FRAME_BUDGET_S = 0.080  # one frame warp + link round trip; parent waits FRAME_WAIT_S 0.100 s
WARMUP_TIMEOUT_S = 0.9  # later warmups: parent's pre-run CALL_WAIT_S is 1.0 s
FIRST_WARMUP_TIMEOUT_S = 30.0  # the first warmup also compiles the local warp (load wait is 60 s)
ENGINE_BUILD_TIMEOUT_S = 600.0  # engine upload/build on the Jetson; modeld's load wait still bounds it

SPECS_DIR = Path(__file__).with_name("jetlink_specs")
VISION_INPUT_NAMES = ("img", "big_img")


def _compile_copy(tensor):
  from tinygrad.engine.jit import CapturedJit
  from tinygrad.tensor import Tensor
  fn, externs = Tensor.export(tensor)
  jit = CapturedJit(tensor, Tensor.compile(fn), externs, [], [], {})
  return lambda: jit([], {})


def _input_view(buffer, shape, dtype, offset: int):
  from tinygrad.tensor import Tensor
  from tinygrad.uop.ops import UOp
  view = buffer.view(math.prod(shape) * dtype.itemsize, offset).ensure_allocated()
  return Tensor(UOp.from_buffer(view, dtype)).reshape(shape)


class TinygradCameraWarp:
  """The compiled camera warp of the local model (QCOM on the comma), returning uint8 (2,6,128,256)."""

  def __init__(self, cam_w: int, cam_h: int):
    from tinygrad import Tensor
    from tinygrad.codegen.compile import lower_and_compile
    from tinygrad.dtype import dtypes
    from tinygrad.helpers import round_up
    from openpilot.common.hardware import AGNOS
    from openpilot.selfdrive.modeld.helpers import MODELS_DIR
    from openpilot.system.camerad.cameras.nv12_info import get_nv12_info

    self.cam_w, self.cam_h = cam_w, cam_h
    self.device = "QCOM" if AGNOS else ("METAL" if sys.platform == "darwin" else "CPU:LLVM")
    path = MODELS_DIR / f"driving_warp_{cam_w}x{cam_h}_tinygrad.pkl"
    with open(path, "rb") as f:
      self.run_warp = pickle.load(f)["run"]
    self.run_warp.captured._linear = lower_and_compile(self.run_warp.captured._linear)
    stride, y_height, uv_height, _ = get_nv12_info(cam_w, cam_h)
    self.frame_copy_size = stride * (y_height + uv_height)
    npy_size = round_up(2 * 3 * 3 * 4, 128)
    self.packed = np.zeros(npy_size + 2 * self.frame_copy_size, dtype=np.uint8)
    self.frames = self.packed[npy_size:].reshape(2, self.frame_copy_size)
    self.tfm = np.ndarray((2, 3, 3), dtype=np.float32, buffer=self.packed, offset=0)
    self.input_host = Tensor(self.packed, device="NPY")
    self.input_device = self.input_host.to(self.device)
    self.copy_inputs = _compile_copy(self.input_device)
    self.copy_inputs()
    self.frame_view = _input_view(self.input_device._buffer(), self.frames.shape, dtypes.uint8, npy_size)
    self.tfm_view = _input_view(self.input_device._buffer(), (2, 3, 3), dtypes.float32, 0)
    self.warp_inputs = {"input_frame": self.frame_view, "M_inv": self.tfm_view}

  def warp(self, bufs, transforms) -> np.ndarray:
    for i, key in enumerate(VISION_INPUT_NAMES):
      np.copyto(self.frames[i], np.frombuffer(bufs[key].data, dtype=np.uint8, count=self.frame_copy_size))
      self.tfm[i] = np.asarray(transforms[key], dtype=np.float32)
    self.copy_inputs()
    images = self.run_warp(**self.warp_inputs).numpy()
    if images.dtype != np.uint8 or images.shape != (2, 6, 128, 256):
      raise ValueError(f"local warp returned {images.dtype} {images.shape}, expected uint8 (2, 6, 128, 256)")
    return images


def open_camera_warp(cam_w: int, cam_h: int):
  """Factory seam for tests: KOVA_JETLINK_WARP=module:function returns an object with warp(bufs, transforms)."""
  spec = os.environ.get("KOVA_JETLINK_WARP")
  if spec:
    mod_name, attr = spec.split(":", 1)
    return getattr(importlib.import_module(mod_name), attr)(cam_w, cam_h)
  return TinygradCameraWarp(cam_w, cam_h)


def open_transport():
  """The comma end of the link. Tests set KOVA_JETLINK_TRANSPORT=unix:<path> or tcp:<host>:<port>."""
  override = os.environ.get("KOVA_JETLINK_TRANSPORT")
  if override:
    from openpilot.kovapilot.models.jetlink_client import SocketTransport
    if override.startswith("unix:"):
      return SocketTransport.connect_unix(override[5:])
    if override.startswith("tcp:"):
      host, _, port = override[4:].rpartition(":")
      return SocketTransport.connect_tcp(host, int(port))
    raise RuntimeError(f"unknown KOVA_JETLINK_TRANSPORT: {override}")
  from openpilot.kovapilot.models import jetlink_gadget
  from third_party.jetlink.transport.ffs import FfsTransport
  jetlink_gadget.setup()
  return FfsTransport(jetlink_gadget.MOUNT, gadget=jetlink_gadget.GADGET)


def selected_entry() -> tuple[dict, str]:
  """(catalog entry, sha256) of the selected big model; raises unless it is a Jetson model."""
  active = library.read_active()
  if active is None:
    raise RuntimeError("no big model selected")
  entry = load_catalog().by_sha.get(active["sha256"])
  if entry is None or entry["target"] != "jetson":
    raise RuntimeError("the selected model is not a Jetson (JetLink) model")
  return entry, active["sha256"]


def load_entry_spec(entry: dict) -> JetLinkSpec:
  name = entry.get("spec")
  if not isinstance(name, str) or Path(name).name != name or not name.endswith(".json"):
    raise ValueError("catalog entry has no valid JetLink spec")
  spec = load_spec_file(SPECS_DIR / name)
  if spec.sha256 != entry["sha256"] or spec.nbytes != entry.get("sizeBytes"):
    raise ValueError("JetLink spec does not match the catalog model")
  return spec


class JetLinkModelState:
  """ModelState contract over the Jetson JetLink link (built in the big-model worker child)."""

  def __init__(self, cam_w: int, cam_h: int, chestnut: bool = True):
    from openpilot.system.camerad.cameras.nv12_info import get_nv12_info

    if not chestnut:
      raise ValueError("JetLinkModelState is a big (chestnut) model factory")
    self.chestnut = True
    self.kova_backend = "jetlink"
    self.kova_smu_supported = False
    self.kova_nonfinite = None
    self.cam_w, self.cam_h = cam_w, cam_h
    stride, y_height, uv_height, _ = get_nv12_info(cam_w, cam_h)
    self.frame_copy_size = stride * (y_height + uv_height)
    self.vision_input_names = VISION_INPUT_NAMES
    self.entry, sha = selected_entry()
    self.sha256 = sha
    self.spec = load_entry_spec(self.entry)
    self.output_slices = dict(self.spec.output_slices)
    self.model_path = library.model_path(library.default_root(), sha)
    self.parser = Parser()
    self.prev_desire = np.zeros(8, dtype=np.float32)
    self.reset_next = True
    self.frame_id = 0
    self.warmups = 0
    self.last_link_timings = (0, 0, 0)
    self.transport = None
    self.client = None
    try:
      self.transport = open_transport()
      self.client = JetLinkClient(self.transport, name="kova-bigproc")
      hello = self.client.hello()
      self.client.check_host_capability(self.spec)
      server_spec = self.client.ensure_engine(sha, self.spec.nbytes, onnx_path=self.model_path,
                                              frame_skip=self.spec.frame_skip,
                                              build_timeout=ENGINE_BUILD_TIMEOUT_S)
      if server_spec.to_dict() != self.spec.to_dict():
        raise RuntimeError("Jetson engine spec differs from the pinned model contract")
      if self.client.hello_info.get("stateful_v2") is not True:
        raise RuntimeError(f"Jetson hello lacks stateful_v2 ({hello})")
      self.warp = open_camera_warp(cam_w, cam_h)
    except Exception:
      self.close()
      raise

  # ---- the ModelState surface --------------------------------------------------------------------------------------
  def _prepare(self, bufs, transforms, inputs):
    images = self.warp.warp(bufs, transforms)
    if images.dtype != np.uint8 or tuple(images.shape) != tuple(self.spec.warped_shape):
      raise ValueError(f"warped image {images.dtype} {images.shape} != {self.spec.warped_shape}")
    desire = np.asarray(inputs["desire_pulse"], dtype=np.float32).copy()
    traffic = np.asarray(inputs["traffic_convention"], dtype=np.float32)
    action = np.asarray(inputs["action_t"], dtype=np.float32)
    if desire.shape != (8,) or traffic.shape != (2,) or action.shape != (2,):
      raise ValueError("JetLink scalar input shape mismatch")
    desire[0] = 0
    pulse = np.where(desire - self.prev_desire > 0.99, desire, 0.0)
    self.prev_desire[:] = desire
    controls = np.concatenate((pulse, traffic, action)).astype("<f4")
    if not np.isfinite(controls).all():
      raise ValueError("JetLink nonfinite input")
    if self.spec.navigation:
      nav_map = inputs.get("nav_map")
      nav_vec = inputs.get("navigation")
      nav_map = np.zeros(NAV_MAP_PIXELS, np.float32) if nav_map is None else np.asarray(nav_map, np.float32).reshape(-1)
      nav_vec = np.zeros(NAVIGATION_FLOATS, np.float32) if nav_vec is None else np.asarray(nav_vec, np.float32).reshape(-1)
      if nav_map.shape != (NAV_MAP_PIXELS,) or nav_vec.shape != (NAVIGATION_FLOATS,):
        raise ValueError("JetLink navigation input shape mismatch")
      if not (np.isfinite(nav_map).all() and np.isfinite(nav_vec).all()):
        raise ValueError("JetLink nonfinite navigation input")
      packed = np.concatenate((controls, nav_map, nav_vec)).astype("<f4")
    else:
      packed = controls
    return np.ascontiguousarray(images), packed

  def _infer(self, warped: np.ndarray, packed: np.ndarray, reset: bool, timeout_s: float) -> np.ndarray:
    frame_id = self.frame_id
    self.frame_id = (self.frame_id + 1) & 0xFFFFFFFF
    deadline_ns = time.monotonic_ns() + int(timeout_s * 1e9)
    seq = self.client.infer_begin(warped, packed, frame_id, reset, deadline_ns)
    output = self.client.infer_end(seq, deadline_ns)
    self.last_link_timings = self.client.last_timings
    if output.shape != (self.spec.output_nelem,) or not np.isfinite(output).all():
      raise RuntimeError("JetLink output is invalid")
    return output

  def _parse(self, output: np.ndarray) -> dict:
    sliced = {name: output[np.newaxis, value].copy() for name, value in self.output_slices.items()}
    parsed = self.parser.parse_outputs(sliced)
    if any(not np.isfinite(value).all() for value in parsed.values() if isinstance(value, np.ndarray)):
      self.kova_nonfinite = output.copy()
      raise RuntimeError("model output not finite")
    return parsed

  def run(self, bufs, transforms, inputs, after_enqueue=None):
    if self.client is None or self.client.dead:
      raise RuntimeError("JetLink link is not usable")
    warped, packed = self._prepare(bufs, transforms, inputs)
    frame_id = self.frame_id
    self.frame_id = (self.frame_id + 1) & 0xFFFFFFFF
    deadline_ns = time.monotonic_ns() + int(FRAME_BUDGET_S * 1e9)
    try:
      seq = self.client.infer_begin(warped, packed, frame_id, self.reset_next, deadline_ns)
      if after_enqueue is not None:
        after_enqueue()
      output = self.client.infer_end(seq, deadline_ns)
    except Exception:
      self.close()
      raise
    self.last_link_timings = self.client.last_timings
    self.reset_next = False
    return self._parse(output)

  def warmup(self) -> None:
    if self.client is None or self.client.dead:
      raise RuntimeError("JetLink link is not usable")
    self.warmups += 1
    timeout = FIRST_WARMUP_TIMEOUT_S if self.warmups == 1 else WARMUP_TIMEOUT_S
    dummy_bufs = {name: np.zeros(self.frame_copy_size, dtype=np.uint8) for name in self.vision_input_names}
    eye = np.eye(3, dtype=np.float32)
    dummy_tf = {name: eye for name in self.vision_input_names}
    dummy_inputs = {"desire_pulse": np.zeros(8, dtype=np.float32),
                    "traffic_convention": np.zeros(2, dtype=np.float32),
                    "action_t": np.zeros(2, dtype=np.float32)}
    self.prev_desire[:] = 0
    try:
      warped, packed = self._prepare(dummy_bufs, dummy_tf, dummy_inputs)
      self._infer(warped, packed, reset=True, timeout_s=timeout)
    except Exception:
      self.close()
      raise
    self.prev_desire[:] = 0
    self.reset_next = True

  def kova_remote_backup(self):
    """No local model memory to copy: a NaN frame switches to the small model as before."""
    return None

  def close(self) -> None:
    client, self.client = self.client, None
    if client is not None:
      client.close()
    transport, self.transport = self.transport, None
    if transport is not None and client is None:
      try:
        transport.close()
      except Exception:
        pass
