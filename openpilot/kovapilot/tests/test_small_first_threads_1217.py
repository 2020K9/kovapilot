"""KOVA kova_smallthread_1217: tinygrad's flags of their own for the big model loader and the watcher (kovapilot/models/tinygrad_threads.py).

The car (12/17 19:36, c7f73a37e, the small model first switch on): 2.28 s after the small model started modeld died in its frame
loop, 'AssertionError: usage of device CPU disallowed' (the big model loader thread had lowered tinygrad's ALLOW_DEVICE_USAGE, a value
the whole process shares). These run the real tinygrad on the CPU, a few seconds: the old way (no copy) dies as the car did, a thread
with own_flags keeps its changes to itself, both ways round; off (own_flags never called) tinygrad's ContextVar is not touched.
Every test puts tinygrad's classes back as they were (tinygrad_threads.uninstall) and the shared values as they were.
KOVA: 고치기 전 꼴은 차처럼 죽고, own_flags 실은 표시를 자기만 바꿈(거꾸로도) · 끄면 tinygrad 손 0 · 시험마다 되돌림.
"""
import threading
import time
import uuid
from pathlib import Path

import numpy as np
import pytest

pytest.importorskip("tinygrad")
from tinygrad import Tensor, Device
from tinygrad import helpers as tgh
from tinygrad.helpers import Context, ContextVar

from openpilot.kovapilot.models import small_first as sf
from openpilot.kovapilot.models import tinygrad_threads as tt

OP = Path(__file__).resolve().parents[2]
ALLOW = tgh.ALLOW_DEVICE_USAGE
DEV_CLASS = type(tgh.DEV)
MESSAGE = "usage of device CPU disallowed"


def _shared() -> dict:
  return {k: dict(v.__dict__) for k, v in ContextVar._cache.items()}


@pytest.fixture(autouse=True)
def as_it_was():
  tt.uninstall()
  before = _shared()
  keys = set(ContextVar._cache)
  Device["CPU"]  # opened before any thread (as the small model's load opens its devices before the loader starts)
  yield
  tt.uninstall()
  for k in set(ContextVar._cache) - keys:  # flags a test made
    del ContextVar._cache[k]
  for k, d in before.items():
    var = ContextVar._cache[k]
    var.__dict__.clear()
    var.__dict__.update(d)
  assert "value" not in ContextVar.__dict__ and isinstance(DEV_CLASS.__dict__["_value"], list)


def start(fn, own: bool) -> threading.Thread:
  t = threading.Thread(target=tt.own_flags(fn) if own else fn, daemon=True)
  t.start()
  return t


def device_cpu_ok() -> bool:
  try:
    Device["CPU"]
    return True
  except AssertionError as e:
    assert MESSAGE in str(e)
    return False


class Holder:
  """A thread inside Context(**kw) (what it saw there in .seen, whether Device['CPU'] worked there in .device_ok), held until release()."""

  def __init__(self, own: bool, **kw):
    self.inside, self.go, self.seen, self.device_ok = threading.Event(), threading.Event(), {}, None

    def run():
      with Context(**kw):
        self.seen = {k: ContextVar._cache[k].value for k in kw}
        self.device_ok = device_cpu_ok()
        self.inside.set()
        self.go.wait(10)
    self.t = start(run, own)
    assert self.inside.wait(10)

  def release(self):
    self.go.set()
    self.t.join(10)
    assert not self.t.is_alive()


def _capture(tensor):
  # modeld.compile_copy's form (kovapilot/models/output_hold.py _capture: both tinygrad versions)
  from openpilot.kovapilot.models.output_hold import _capture as capture
  return capture(tensor)


# ---- before: no copy (the car) -------------------------------------------------------------------------------------------------
def test_before_a_thread_lowering_the_flag_kills_the_frame_loop_device_use():
  h = Holder(False, ALLOW_DEVICE_USAGE=0)
  try:
    assert ALLOW.value == 0 and not device_cpu_ok()  # the car's assert, in the main thread
  finally:
    h.release()
  assert ALLOW.value == 1 and device_cpu_ok()


def test_before_a_first_jit_call_in_the_frame_loop_dies_as_on_the_car():
  host = np.arange(64, dtype=np.float32)
  jit = _capture(Tensor(host, device="NPY").to("CPU"))
  h = Holder(False, ALLOW_DEVICE_USAGE=0)
  try:
    with pytest.raises(AssertionError, match=MESSAGE) as e:
      jit([], {})
    assert any(f.name in ("link_linear", "run_linear", "exec_kernel", "__getitem__") for f in e.traceback)
  finally:
    h.release()


def test_before_two_threads_out_of_turn_leave_the_flag_lowered_for_good():
  steps = [threading.Event() for _ in range(4)]
  a, b = start(_in_out(steps, None, 0, 1, 2), False), start(_in_out(steps, 0, 1, 2, 3), False)  # a in, b in, a out, b out
  a.join(10)
  b.join(10)
  assert ALLOW.value == 0 and not device_cpu_ok()  # both ended, the flag stays lowered


# ---- after: own_flags ------------------------------------------------------------------------------------------------------
def test_a_own_thread_lowering_the_flag_keeps_it_to_itself():
  h = Holder(True, ALLOW_DEVICE_USAGE=0)
  try:
    assert h.seen == {"ALLOW_DEVICE_USAGE": 0} and h.device_ok is False  # tinygrad's own check still works inside that thread
    assert ALLOW.value == 1 and device_cpu_ok()
  finally:
    h.release()
  assert ALLOW.value == 1 and device_cpu_ok()


def _in_out(steps, wait_in, entered, wait_out, done):
  """A thread body: in Context(ALLOW_DEVICE_USAGE=0) after steps[wait_in], out after steps[wait_out] (the order of ⓑ)."""
  def run():
    if wait_in is not None:
      steps[wait_in].wait(10)
    with Context(ALLOW_DEVICE_USAGE=0):
      steps[entered].set()
      steps[wait_out].wait(10)
    steps[done].set()
  return run


def test_b_own_threads_out_of_turn_leave_nothing():
  for main_is_first in (False, True):
    steps = [threading.Event() for _ in range(4)]
    b = start(_in_out(steps, 0, 1, 2, 3), True)
    if main_is_first:  # the frame loop's own realize/compile against the loader's
      _in_out(steps, None, 0, 1, 2)()
    else:
      start(_in_out(steps, None, 0, 1, 2), True).join(10)
    b.join(10)
    assert ALLOW.value == 1 and device_cpu_ok(), main_is_first


def test_c_real_cpu_kernels_first_and_again_while_an_own_thread_compiles():
  host = np.arange(256, dtype=np.float32)
  a = Tensor(host, device="NPY").to("CPU").realize()
  jits = [_capture(Tensor(host, device="NPY").to("CPU"))] + [_capture(((a * float(i + 1)) + 0.5).contiguous()) for i in range(8)]
  stop, done = threading.Event(), {"n": 0, "error": None}

  def compiler():  # new kernels each time (new shapes and constants)
    try:
      while not stop.is_set():
        done["n"] += 1
        m = 32 + done["n"]
        (Tensor.ones(m, m) * float(done["n"]) + 1.).sum(axis=1).realize()
    except Exception as e:
      done["error"] = repr(e)
  t = start(compiler, True)
  try:
    t0 = time.monotonic()
    while done["n"] < 2 and time.monotonic() - t0 < 20:
      time.sleep(0.01)
    for j in jits:  # first calls (link) with the other thread compiling
      j([], {})
      time.sleep(0.01)
    for _ in range(20):  # and again
      for j in jits:
        j([], {})
      time.sleep(0.01)
  finally:
    stop.set()
    t.join(30)
  assert done["error"] is None and done["n"] >= 2
  assert np.array_equal(jits[0]([], {})[0].numpy(), host) and np.array_equal(jits[3]([], {})[0].numpy(), host * 3. + 0.5)
  assert ALLOW.value == 1 and device_cpu_ok()


def test_the_main_threads_context_does_not_reach_an_own_thread():
  ask, answer, seen = threading.Event(), threading.Event(), {}

  def run():
    ask.wait(10)
    seen.update(allow=ALLOW.value, dev=list(tgh.DEV.value), beam=tgh.BEAM.value, device_ok=device_cpu_ok())
    answer.set()
  dev_before, beam_before = list(tgh.DEV.value), tgh.BEAM.value
  t = start(run, True)
  with Context(ALLOW_DEVICE_USAGE=0, BEAM=beam_before + 3, DEV="CPU:LLVM"):
    ask.set()
    assert answer.wait(10)
  t.join(10)
  assert seen == {"allow": 1, "dev": dev_before, "beam": beam_before, "device_ok": True}


def test_the_shared_values_are_as_before_once_an_own_thread_ends():
  before = {k: v.__dict__.get("value", v.__dict__.get("_value")) for k, v in ContextVar._cache.items()}

  def run():
    tgh.BEAM.value = 4
    tgh.DEBUG.value = 0
    tgh.DEV.value = "CPU:LLVM"
    tgh.NO_MEMORY_PLANNER.value = 1
    with Context(ALLOW_DEVICE_USAGE=0, JIT=0):
      pass
    ALLOW.value = 0  # a direct set, not put back
  start(run, True).join(10)
  after = {k: v.__dict__.get("value", v.__dict__.get("_value")) for k, v in ContextVar._cache.items()}
  assert after == before and ALLOW.value == 1 and device_cpu_ok()


def test_off_tinygrad_untouched():
  first = sf.SmallFirst(False)
  fn = lambda: None  # noqa: E731
  assert first.thread_target(fn) is fn
  assert first.begin(threading.Thread(target=fn), lambda: None, "x") is False and first.watcher is None
  assert sf.SmallFirst.from_params(None, False).enabled is False
  assert "value" not in ContextVar.__dict__ and isinstance(DEV_CLASS.__dict__["_value"], list) and not tt.installed()
  # importing the module or reading values changes nothing either
  assert ALLOW.value == 1 and "value" not in ContextVar.__dict__


def test_a_flag_made_in_an_own_thread_is_shared_with_its_value_as_made():
  key = f"KOVA_SMALLTHREAD_{uuid.uuid4().hex[:8].upper()}"
  made = {}

  def run():
    made["var"] = ContextVar(key, 7)
    made["var"].value = 8  # a later set in this thread: this thread's only
    with Context(**{key: 9}):
      made["inside"] = ContextVar._cache[key].value
    made["after"] = ContextVar._cache[key].value
  start(run, True).join(10)
  assert made["inside"] == 9 and made["after"] == 8
  assert ContextVar._cache[key].value == 7  # every thread sees its value as made
  seen = {}
  start(lambda: seen.update(v=ContextVar._cache[key].value), True).join(10)
  assert seen == {"v": 7}


def test_the_loader_and_the_watcher_are_separate_from_each_other():
  a_in, b_seen, b_in, done = threading.Event(), {}, threading.Event(), threading.Event()
  a_seen = {}

  def loader():
    with Context(ALLOW_DEVICE_USAGE=0, DEV="CPU:LLVM"):
      a_in.set()
      b_in.wait(10)
      a_seen.update(beam=tgh.BEAM.value)
      done.wait(10)

  def watcher():
    a_in.wait(10)
    b_seen.update(allow=ALLOW.value, dev=list(tgh.DEV.value))
    with Context(BEAM=beam_before + 2):
      b_in.set()
      done.wait(10)
  dev_before, beam_before = list(tgh.DEV.value), tgh.BEAM.value
  ta, tb = start(loader, True), start(watcher, True)
  assert b_in.wait(10)
  time.sleep(0.05)
  done.set()
  ta.join(10)
  tb.join(10)
  assert b_seen == {"allow": 1, "dev": dev_before} and a_seen == {"beam": beam_before}
  assert ALLOW.value == 1 and list(tgh.DEV.value) == dev_before and tgh.BEAM.value == beam_before


def _sentinel(var):
  if isinstance(var, DEV_CLASS):
    return "CPU:LLVM;NPY"
  v = var.value
  return "kova_smallthread" if isinstance(v, str) else 12345


def test_every_flag_of_the_cache_is_per_thread():
  names = sorted(ContextVar._cache)
  assert len(names) > 40
  set_in_thread, go, seen_main_side = threading.Event(), threading.Event(), {}
  thread_view = {}

  def run():
    for k in names:
      ContextVar._cache[k].value = _sentinel(ContextVar._cache[k])
    thread_view.update({k: ContextVar._cache[k].value for k in names})
    set_in_thread.set()
    go.wait(10)
    seen_main_side.update({k: ContextVar._cache[k].value for k in names})  # after the main thread set its own sentinels
  before = {k: ContextVar._cache[k].value for k in names}
  t = start(run, True)
  assert set_in_thread.wait(10)
  try:
    assert tt.UNISOLATED == []
    assert {k: ContextVar._cache[k].value for k in names} == before  # nothing reached the main thread
    for k in names:
      expect = _sentinel(ContextVar._cache[k])
      got = thread_view[k]
      assert (got == [tgh.Target.parse(x) for x in expect.split(";")]) if isinstance(ContextVar._cache[k], DEV_CLASS) else got == expect, k
    for k in names:  # and the other way round: the main thread's sets do not reach the thread
      ContextVar._cache[k].value = 54321 if not isinstance(before[k], (str, list)) else before[k]
    go.set()
    t.join(10)
    assert seen_main_side == thread_view
  finally:
    for k in names:
      ContextVar._cache[k].value = before[k]


def test_small_first_gives_both_threads_their_own_flags(monkeypatch):
  first = sf.SmallFirst(True, log_line=lambda phase, fields: None)
  wrapped = first.thread_target(lambda: None)
  assert getattr(wrapped, "kova_own_flags", False) is True and tt.installed()
  inside, go, seen = threading.Event(), threading.Event(), {}

  def watch(self, loader, get_big, path):
    with Context(ALLOW_DEVICE_USAGE=0):
      seen["allow"] = ALLOW.value
      inside.set()
      go.wait(10)
    self.result = (None, 0., "test")
  monkeypatch.setattr(sf.SmallFirst, "_watch", watch)
  loader = threading.Thread(target=first.thread_target(lambda: None), daemon=True)
  loader.start()
  assert first.begin(loader, lambda: None, "x") is True
  assert inside.wait(10)
  try:
    assert seen == {"allow": 0} and ALLOW.value == 1 and device_cpu_ok()
  finally:
    go.set()
    first.watcher.join(10)
  # modeld makes the big model loader thread through it (one line, off = load_big itself)
  src = (OP / "selfdrive/modeld/modeld.py").read_text(encoding="utf-8")
  assert src.count("loader = threading.Thread(target=small_first.thread_target(load_big), daemon=True)") == 1
  assert src.count("threading.Thread(") == 1
