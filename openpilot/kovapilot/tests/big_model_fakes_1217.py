"""KOVA kova_carrotproc_1217: big models the child process builds by name in tests (test_big_model_proc_1217.py, the long runs).
Not a test file. FakeBig: a pure-numpy ModelState stand-in with knobs (env, read when it is built in the child); CpuModelState: the
stock ModelState on the worker CPU (the tinygrad CPU:LLVM pkl of KOVA_BIGM_MODELS, as kova_smallthread_1217's harness).
KOVA: 시험에서 큰 모델 자식이 이름으로 부르는 것 — 가짜(FakeBig)와 워커 CPU 진짜 ModelState(CpuModelState).
"""
import importlib.util
import os
import sys
import time
import types
from pathlib import Path
from types import SimpleNamespace

import numpy as np

MODELS = Path(os.environ.get("KOVA_BIGM_MODELS", "/home/ec2-user/kova/tmp/carrotproc_1217/models"))
TG = Path(os.environ.get("KOVA_BIGM_TG", "/home/ec2-user/kova/wt/carrotproc-1217-tinygrad"))


def _env_f(name: str, default: float = 0.) -> float:
  return float(os.environ.get(name, default) or default)


class FakeGpuState:
  """The stock ChestnutGpuState's shape for the child's eGPU read (KOVA_FAKEBIG_SMU): metrics of its own on each read."""
  reads = 0

  def __init__(self, pm, big):
    self.big, self.valid, self.sends, self.metrics = big, True, 0, {}

  def send(self):
    self.sends += 1
    if self.sends % 100 == 1:
      FakeGpuState.reads += 1
      if os.environ.get("KOVA_FAKEBIG_SMU") == "fail":
        self.valid = False
        self.metrics.clear()
      else:
        self.metrics = {"tempC": 50. + FakeGpuState.reads, "powerDrawW": 30.}
        self.valid = True


class FakeBig:
  """ModelState stand-in. run() answers from the frames' bytes, the transforms and the inputs (deterministic), calls after_enqueue
  between; env knobs (read here, in the child): KOVA_FAKEBIG_LOAD_S / _LOAD_FAIL / _RUN_S + _SLOW_FROM / _NAN_AT / _DIE_AT /
  _WARMUP_S / _SMU."""

  def __init__(self, cam_w, cam_h, chestnut):
    from openpilot.kovapilot.models.big_model_proc import frame_size
    if os.environ.get("KOVA_FAKEBIG_LOAD_FAIL"):
      raise RuntimeError("no target for AMD")
    time.sleep(_env_f("KOVA_FAKEBIG_LOAD_S"))
    if os.environ.get("KOVA_FAKEBIG_SMU"):
      import openpilot.selfdrive.modeld.modeld as modeld
      modeld.ChestnutGpuState = FakeGpuState
    self.chestnut = chestnut
    self.vision_input_names = ('img', 'big_img')
    self.frame_copy_size = frame_size(cam_w, cam_h)
    self.output_slices = {"a": slice(0, 4), "b": slice(4, 9)}
    self.prev_desire = np.zeros(8, dtype=np.float32)
    self.runs = self.warmups = 0
    self.kova_nonfinite = None

  def run(self, bufs, transforms, inputs, after_enqueue=None):
    self.runs += 1
    if (slow := _env_f("KOVA_FAKEBIG_RUN_S")) and self.runs >= int(_env_f("KOVA_FAKEBIG_SLOW_FROM", 1)):
      time.sleep(slow)
    if self.runs == int(_env_f("KOVA_FAKEBIG_DIE_AT")):
      os._exit(9)
    a = np.frombuffer(bufs['img'].data, dtype=np.uint8, count=self.frame_copy_size)
    b = np.frombuffer(bufs['big_img'].data, dtype=np.uint8, count=self.frame_copy_size)
    if after_enqueue is not None:
      after_enqueue()
    edge = np.where(inputs['desire_pulse'] - self.prev_desire > .99, inputs['desire_pulse'], 0)
    self.prev_desire[:] = inputs['desire_pulse']
    out = np.array([a.sum(dtype=np.int64), b.sum(dtype=np.int64), int(a[:4096].sum(dtype=np.int64)), int(b[-4096:].sum(dtype=np.int64)),
                    float(np.asarray(transforms['img']).sum()), float(np.asarray(transforms['big_img']).sum()), float(edge.sum()),
                    float(np.asarray(inputs['traffic_convention']).sum()), float(self.runs)], dtype=np.float64)
    if self.runs == int(_env_f("KOVA_FAKEBIG_NAN_AT")):
      self.kova_nonfinite = np.full(9, np.nan, dtype=np.float32)
      raise RuntimeError("model output not finite")
    return {"a": out[0:4], "b": out[4:9]}

  def warmup(self):
    self.warmups += 1
    time.sleep(_env_f("KOVA_FAKEBIG_WARMUP_S"))
    self.prev_desire[:] = 0


# ---- the stock ModelState on the worker CPU ---------------------------------------------------------------------------------
def tinygrad_10() -> bool:
  """comma 1.0's tinygrad (9ae5c0bd: Tensor.export) - the CPU models are built with it."""
  try:
    from tinygrad.tensor import Tensor
    return hasattr(Tensor, "export")
  except Exception:
    return False


def cpu_models_ready() -> bool:
  return (MODELS / "driving_tinygrad.pkl").is_file() and (TG / "examples/openpilot/helpers.py").is_file() and tinygrad_10()


def cpu_patches(set_attr=setattr) -> None:
  """The stock modeld's model loading on the worker CPU (kova_smallthread_1217 REPRO 2절 ①~④·⑥): both models from the CPU pkl,
  the warp pkl from MODELS, load_oob on CPU:LLVM, an error word of 0 on the CPU device, the 1.0 tinygrad's examples helpers."""
  name = "tinygrad_repo.examples.openpilot.helpers"
  if name not in sys.modules or not getattr(sys.modules[name], "kova_cpu", False):
    for pkg in ("tinygrad_repo", "tinygrad_repo.examples", "tinygrad_repo.examples.openpilot"):
      m = types.ModuleType(pkg)
      m.__path__ = []
      sys.modules[pkg] = m
    spec = importlib.util.spec_from_file_location(name, TG / "examples/openpilot/helpers.py")
    mod = importlib.util.module_from_spec(spec)
    sys.modules[name] = mod
    spec.loader.exec_module(mod)
    mod.kova_cpu = True
  import openpilot.selfdrive.modeld.helpers as mhelpers
  import openpilot.selfdrive.modeld.modeld as modeld
  from tinygrad import Device
  real_load_oob = getattr(mhelpers, "kova_real_load_oob", mhelpers.load_oob)
  mhelpers.kova_real_load_oob = real_load_oob
  pkl = MODELS / "driving_tinygrad.pkl"
  set_attr(modeld, "modeld_pkl_path", lambda is_big: pkl)
  set_attr(modeld, "MODELS_DIR", MODELS)
  set_attr(mhelpers, "MODELS_DIR", MODELS)
  set_attr(modeld, "load_oob", lambda path, chestnut=False: real_load_oob(path, False))
  cpu = Device["CPU"]
  if not hasattr(cpu, "error_state"):
    set_attr(cpu, "error_state", SimpleNamespace(host=SimpleNamespace(view=lambda fmt: [0])))


try:
  from openpilot.selfdrive.modeld.modeld import ModelState as _StockModelState
except Exception:  # modeld.py needs comma 1.0's tinygrad (the test kit's .venv one is older): FakeBig only
  _StockModelState = None


def modeld_importable() -> bool:
  return _StockModelState is not None


class CpuModelState:
  """CpuModelState(cam_w, cam_h, chestnut) = the stock ModelState after cpu_patches (in whichever process builds it)."""

  def __new__(cls, cam_w, cam_h, chestnut):
    cpu_patches()
    return _StockModelState(cam_w, cam_h, chestnut)
