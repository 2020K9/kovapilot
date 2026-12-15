"""kova_uistart_1209 (janpoo 12/09 16:54 '전환 시점에 상당히 버벅거림', 17:17 '1. A 2. A'): after a start the UI keeps the
renderer FIFO 53 until the first modelV2 of this drive (at most 60 s), then lowers itself as before (normal priority, nice 19).

시동 뒤 이번 주행 첫 modelV2 가 올 때까지(최대 60 s)만 화면을 FIFO 53 으로 두고, 그 뒤엔 지금처럼 보통·nice 19 로 내림.
The scheduler calls are recorded on a fake os; the behaviour before (69e735fca) is kept below word for word to compare with.
"""
import inspect
import itertools
import os
import random
from pathlib import Path
from types import SimpleNamespace

import pytest

os.environ.setdefault("RAYLIB_BACKEND", "headless")

from openpilot.selfdrive.ui import ui as ui_mod
from openpilot.selfdrive.ui.ui_state import UIState

OP = Path(__file__).resolve().parents[2]
LOWER = ("sched", 0, os.SCHED_OTHER | os.SCHED_RESET_ON_FORK, 0)
FIFO53 = ("sched", 0, os.SCHED_FIFO | os.SCHED_RESET_ON_FORK, 53)


class FakeOs:
  """Records the scheduler calls; raising nice again is not allowed, like on the device."""
  SCHED_OTHER = os.SCHED_OTHER
  SCHED_FIFO = os.SCHED_FIFO
  SCHED_RESET_ON_FORK = os.SCHED_RESET_ON_FORK
  PRIO_PROCESS = os.PRIO_PROCESS
  sched_param = os.sched_param

  def __init__(self, tids=(11, 12)):
    self.calls: list[tuple] = []
    self.nice: dict[int, int] = {}
    self.tids = list(tids)

  def thread_ids(self) -> list[int]:
    return list(self.tids)

  def sched_setscheduler(self, pid, policy, param):
    self.calls.append(("sched", pid, policy, param.sched_priority))

  def getpriority(self, which, tid):
    return self.nice.get(tid, 0)

  def setpriority(self, which, tid, n):
    self.calls.append(("nice", tid, n))
    if n < self.nice.get(tid, 0):
      raise PermissionError
    self.nice[tid] = n


class Before:
  """OnroadScheduling of 69e735fca (kova_cpu50impl_1202), word for word, on a FakeOs."""

  def __init__(self, fos: FakeOs):
    self.fos = fos
    self.onroad: bool | None = None
    self.next_sweep = 0.0

  def update(self, onroad: bool, now: float) -> None:
    fos = self.fos
    if onroad == self.onroad:
      if onroad and now >= self.next_sweep:
        self.next_sweep = now + ui_mod.SWEEP_S
        self._set_nice(ui_mod.ONROAD_NICE)
      return
    self.onroad = onroad
    self.next_sweep = now + ui_mod.SWEEP_S
    try:
      if onroad:
        fos.sched_setscheduler(0, fos.SCHED_OTHER | fos.SCHED_RESET_ON_FORK, fos.sched_param(0))
        self._set_nice(ui_mod.ONROAD_NICE)
      else:
        self._set_nice(0)
        fos.sched_setscheduler(0, fos.SCHED_FIFO | fos.SCHED_RESET_ON_FORK, fos.sched_param(53))
    except OSError:
      pass

  def _set_nice(self, nice: int) -> None:
    for tid in self.fos.thread_ids():
      try:
        if self.fos.getpriority(self.fos.PRIO_PROCESS, tid) != nice:
          self.fos.setpriority(self.fos.PRIO_PROCESS, tid, nice)
      except ProcessLookupError:
        pass
      except PermissionError:
        pass


@pytest.fixture
def fos(monkeypatch):
  f = FakeOs()
  monkeypatch.setattr(ui_mod, "os", f)
  monkeypatch.setattr(ui_mod, "thread_ids", f.thread_ids)
  return f


def new(realtime=True):
  return ui_mod.OnroadScheduling(realtime=realtime)


# ***** the window *****

def test_same_limit_as_the_big_model_timeout():
  assert ui_mod.OnroadScheduling.STARTING_MAX_S == 60.0
  # modeld gives the big model this long (read, not imported)
  assert "BIG_MODEL_TIMEOUT = 60\n" in (OP / "selfdrive/modeld/modeld.py").read_text()


def test_starting_keeps_fifo53_no_calls(fos):
  s = new()
  s.update(False, 0.0)  # offroad first, as at boot
  offroad = list(fos.calls)
  assert offroad[-1] == FIFO53
  for i in range(1, 400):  # 20 s at 20 frames a second
    s.update(True, 1.0 + i * 0.05, starting=True)
  assert fos.calls == offroad  # nothing changed while the model is not up


def test_model_up_lowers_at_the_next_update_like_before(fos):
  s = new()
  s.update(False, 0.0)
  n0 = len(fos.calls)
  s.update(True, 1.0, starting=True)
  s.update(True, 14.0, starting=True)
  assert len(fos.calls) == n0
  s.update(True, 14.05, starting=False)  # the first modelV2 of this drive came
  after = fos.calls[n0:]
  assert after[0] == LOWER
  assert after[1:] == [("nice", 11, 19), ("nice", 12, 19)]
  # the same calls the start made before, at that moment
  ref = FakeOs()
  b = Before(ref)
  b.update(False, 0.0)
  m0 = len(ref.calls)
  b.update(True, 14.05)
  assert ref.calls[m0:] == after


@pytest.mark.parametrize("t, lowered", [(59.9, False), (59.999, False), (60.0, True), (60.1, True)])
def test_60s_limit_without_the_model(fos, t, lowered):
  s = new()
  s.update(False, 0.0)
  s.update(True, 10.0, starting=True)
  n0 = len(fos.calls)
  s.update(True, 10.0 + t, starting=True)
  assert (fos.calls[n0:n0 + 1] == [LOWER]) is lowered
  if not lowered:
    assert len(fos.calls) == n0


def test_not_raised_again_when_the_model_drops(fos):
  s = new()
  s.update(False, 0.0)
  s.update(True, 1.0, starting=True)
  s.update(True, 15.0, starting=False)
  assert LOWER in fos.calls
  n0 = len(fos.calls)
  fos.tids.append(13)
  for i in range(200):  # starting again (it can't, but even so): only the sweep lowers, nothing goes up
    s.update(True, 15.05 + i * 0.05, starting=True)
  later = fos.calls[n0:]
  assert FIFO53 not in later and all(c[0] == "nice" and c[2] == 19 for c in later)
  assert fos.nice == {11: 19, 12: 19, 13: 19}


def test_offroad_as_before(fos):
  s = new()
  s.update(False, 0.0)
  assert fos.calls == [FIFO53]
  # the drive ends before the model is up: the same offroad calls as before
  s.update(True, 1.0, starting=True)
  n0 = len(fos.calls)
  s.update(False, 9.0, starting=True)
  assert fos.calls[n0:] == [FIFO53]
  # and after a lowered drive
  s.update(True, 10.0, starting=False)
  n1 = len(fos.calls)
  s.update(False, 30.0)
  assert fos.calls[n1:] == [("nice", 11, 0), ("nice", 12, 0), FIFO53]


def test_next_start_waits_again(fos):
  s = new()
  s.update(False, 0.0)
  s.update(True, 1.0, starting=True)
  s.update(True, 13.0, starting=False)
  s.update(False, 100.0)
  fos.nice.clear()  # a new process would start at 0; keep the comparison simple
  n0 = len(fos.calls)
  s.update(True, 200.0, starting=True)
  s.update(True, 210.0, starting=True)
  assert len(fos.calls) == n0
  s.update(True, 212.5, starting=False)
  assert fos.calls[n0] == LOWER


def test_not_realtime_does_nothing(fos):
  s = new(realtime=False)
  for i, (onroad, starting) in enumerate(list(itertools.product([False, True], [False, True])) * 3):
    s.update(onroad, i * 30.0, starting=starting)
  s.update(True, 500.0)
  s.update(False, 501.0)
  assert fos.calls == []


# ***** the default is the behaviour before *****

def _drive(seed: int, n: int = 600):
  rnd = random.Random(seed)
  t, onroad, steps = 0.0, False, []
  for _ in range(n):
    t += rnd.choice([0.05, 0.05, 0.05, 0.5, 3.0])
    if rnd.random() < 0.03:
      onroad = not onroad
    steps.append((onroad, t, rnd.random() < 0.05))
  return steps


@pytest.mark.parametrize("seed", range(20))
def test_no_argument_same_as_before(monkeypatch, seed):
  a, b = FakeOs(), FakeOs()
  monkeypatch.setattr(ui_mod, "os", a)
  monkeypatch.setattr(ui_mod, "thread_ids", a.thread_ids)
  s, ref = new(), Before(b)
  for onroad, t, more in _drive(seed):
    if more:  # a thread started later
      a.tids.append(max(a.tids) + 1)
      b.tids.append(max(b.tids) + 1)
    s.update(onroad, t)
    ref.update(onroad, t)
  assert a.calls == b.calls and a.nice == b.nice


@pytest.mark.parametrize("seed", range(10))
def test_after_the_model_same_calls_as_before_from_then(monkeypatch, seed):
  """From the frame the model is up the calls are the ones the code before made when it saw the start at that frame."""
  rnd = random.Random(seed)
  a, b = FakeOs(), FakeOs()
  monkeypatch.setattr(ui_mod, "os", a)
  monkeypatch.setattr(ui_mod, "thread_ids", a.thread_ids)
  s, ref = new(), Before(b)
  s.update(False, 0.0)
  ref.update(False, 0.0)
  start = 1.0 + rnd.random()
  t_model = start + rnd.uniform(3.0, 25.0)
  t = start
  while t < t_model:
    s.update(True, t, starting=True)
    t += 0.05
  n0 = len(a.calls)
  m0 = len(b.calls)
  for _ in range(2000):  # 100 s of driving, threads coming
    if rnd.random() < 0.01:
      a.tids.append(max(a.tids) + 1)
      b.tids.append(max(b.tids) + 1)
    s.update(True, t, starting=False)
    ref.update(True, t)
    t += 0.05
  s.update(False, t)
  ref.update(False, t)
  assert a.calls[n0:] == b.calls[m0:]
  assert a.calls[n0] == LOWER


# ***** the caller *****

class FakeSM:
  def __init__(self):
    self.frame = -1
    self.recv_frame = {"modelV2": 0, "deviceState": 0}


class FakeUIState:
  """started and the modelV2 frames of a script; received_since_started is UIState's own."""

  def __init__(self, script, screen_mode):
    self.sm = FakeSM()
    self._started_frame = 0
    self._started_prev = False
    self.started = False
    self.screen_mode = screen_mode
    self.script = script
    self.asked: list[str] = []

  def update(self):
    self.sm.frame += 1
    started, model = self.script[self.sm.frame]
    if model:
      self.sm.recv_frame["modelV2"] = self.sm.frame
    self.started = started
    if self.started != self._started_prev:
      if self.started:
        self._started_frame = self.sm.frame
      self._started_prev = self.started

  def received_since_started(self, service):
    self.asked.append(service)
    return UIState.received_since_started(self, service)


def _run_main(monkeypatch, script, screen_mode):
  seen = []

  class Recorder:
    def __init__(self, realtime):
      self.realtime = realtime

    def update(self, onroad, now, starting=False):
      seen.append((onroad, starting))

  fake = FakeUIState(script, screen_mode)

  def render():
    for _ in script:
      yield True, 0.05, 0.01

  monkeypatch.setattr(ui_mod, "ui_state", fake)
  monkeypatch.setattr(ui_mod, "OnroadScheduling", Recorder)
  monkeypatch.setattr(ui_mod, "COMMA_HARDWARE", False)
  monkeypatch.setattr(ui_mod, "config_realtime_process", lambda *a: None)
  monkeypatch.setattr(ui_mod.sys, "setswitchinterval", lambda x: None)
  monkeypatch.setattr(ui_mod, "gui_app", SimpleNamespace(init_window=lambda name: None, render=render))
  monkeypatch.setattr(ui_mod, "MainLayout", lambda: None)
  monkeypatch.setattr(ui_mod, "MiciMainLayout", lambda: None)
  monkeypatch.setattr(ui_mod, "messaging", SimpleNamespace(PubMaster=lambda s: SimpleNamespace(send=lambda *a: None),
                                                            new_message=ui_mod.messaging.new_message))
  ui_mod.main()
  return seen, fake.asked


SCRIPT = ([(False, False)] * 5 + [(True, False)] * 6 + [(True, True)] + [(True, False)] * 4 + [(False, False)] * 3 +
          [(True, False)] * 3 + [(True, True)] + [(True, True)])


@pytest.mark.parametrize("screen_mode", [0, 1])
def test_caller_passes_model_received_since_this_start(monkeypatch, screen_mode):
  seen, asked = _run_main(monkeypatch, SCRIPT, screen_mode)
  assert asked == ["modelV2"] * len(SCRIPT)
  onroad = [o for o, _ in seen]
  assert onroad == [s for s, _ in SCRIPT]
  # starting while onroad: from the start frame until the first modelV2 frame after it
  starting_onroad = [st for (o, st) in seen if o]
  assert starting_onroad == [True] * 6 + [False] * 5 + [True] * 3 + [False] * 2


def test_clock_screen_same_as_driving_view(monkeypatch):
  assert _run_main(monkeypatch, SCRIPT, 1) == _run_main(monkeypatch, SCRIPT, 0)
  # the modelV2 the decision uses is received whatever the screen shows: the UI's SubMaster always has it
  assert "\"modelV2\"," in inspect.getsource(UIState._initialize)
  for fn in (UIState.update, UIState._update_state, UIState._update_status, UIState.received_since_started):
    assert "screen_mode" not in inspect.getsource(fn)


def test_caller_line():
  src = (OP / "selfdrive/ui/ui.py").read_text()
  assert src.count("scheduling.update(ui_state.started, extra_start, starting=not ui_state.received_since_started(\"modelV2\"))") == 1
  # the values stay (kova_cpu50impl_1202, kova_cpufix_1203)
  assert "UI_CORE = 6" in src and "ONROAD_NICE = 19" in src and "SWEEP_S = 2.0" in src
