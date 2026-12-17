"""KOVA kova_logfix_1218: our model log lines through the real cloudlog (SwagLogger) - no line writer swapped out.

The car 12/18 07:53 (2a5368a15, janpoo's comma, the switch on; swaglog 0000092789): small_first._cloudlog_line raised TypeError
('SwagLogger.event() got multiple values for keyword argument error': the pre-run line's own field 'error' next to error=True), the
watcher took that for a failure (big_failed watch_failed) and the big model's child was ended - the small model to the end of that
start. The tests before swapped the line writer out (SmallFirst(log_line=...), a monkeypatched small_first._cloudlog_line or
big_model_proc._log, the long runs' and the simulation's own lambdas), so none of them went through SwagLogger.event. Here a logging
handler on the real cloudlog catches what it writes:
1 every kova_smallfirst line the code makes - each phase small_first writes (read from its source), the pre-run with and without a
  child, with and without an exception;
2 every kova_bigproc line - each place in big_model_proc and big_model_worker that writes one (its field names read from the code),
  and the child's failure lines (step, why) through the worker's own steps;
3 modeld's loading block (as it is in modeld.py) with the default line writer and a fake big model, here and in a child process:
  loaded, pre-runs, hand-over, no watch_failed;
4 cloudlog.event raising (or a value its handlers cannot write, or a field of a fixed name): no line writer raises, a short line
  goes instead, the flow still hands over.
KOVA: 진짜 기록 장치(SwagLogger)로 — 가짜 기록 함수 0. 1 작은 모델 먼저 줄 모든 phase(가짜 입력: 자식 있음/없음·예외 있음/없음) ·
2 큰 모델 프로세스 줄 모든 자리(자식 실패 줄 step·why) · 3 불러오기 → 가짜 입력 → 넘김(watch_failed 0) · 4 기록 장치가 예외를 던져도 넘김까지.
"""
import ast
import json
import logging
import mmap
import os
import pickle
import socket
import sys
import threading
import time
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

from openpilot.cereal import log
from openpilot.common.logging_extra import SwagLogFileFormatter
from openpilot.common.swaglog import cloudlog
from openpilot.kovapilot.models import big_model_proc as bmp
from openpilot.kovapilot.models import big_model_worker as bmw
from openpilot.kovapilot.models import small_first as sf

FAKE = "openpilot.kovapilot.tests.big_model_fakes_1217:FakeBig"
W, H = 1344, 760  # the comma mici cameras (kova_smallperf_1217)
SF, BP = "kova_smallfirst", "kova_bigproc"
WATCH_FAILED = "kova_smallfirst: the big model watcher failed"


class Catch(logging.Handler):
  """On the real cloudlog (added last, after its own stderr and swaglog socket handlers): every record handed on to it."""

  def __init__(self):
    super().__init__(logging.DEBUG)
    self.records: list = []
    self.file = SwagLogFileFormatter(cloudlog)  # the swaglog file's form (typed keys: event$s, error$b, ...)

  def emit(self, record):
    self.records.append(record)

  def events(self, event: str, thread: int | None = None) -> list:
    return [r for r in list(self.records) if isinstance(r.msg, dict) and r.msg.get("event") == event
            and (thread is None or r.thread == thread)]

  def lines(self, event: str) -> list[dict]:
    return [dict(r.msg) for r in self.events(event)]

  def texts(self) -> list[str]:
    return [r.msg for r in list(self.records) if isinstance(r.msg, str)]


@pytest.fixture
def catch():
  h = Catch()
  cloudlog.addHandler(h)
  try:
    yield h
  finally:
    cloudlog.removeHandler(h)


@pytest.fixture
def pidfile(tmp_path, monkeypatch):
  path = str(tmp_path / "child.json")
  monkeypatch.setattr(bmp, "PIDFILE", path)
  return path


@pytest.fixture
def made(monkeypatch):
  """The big model children a test starts (their BigProcess): ended after it by their Popen PID, also when the test fails."""
  procs, before = [], set(threading.enumerate())
  start = bmp.BigProcess.start

  def recorded(self):
    procs.append(self)
    return start(self)
  monkeypatch.setattr(bmp.BigProcess, "start", recorded)
  yield procs
  for t in set(threading.enumerate()) - before:  # the loader and the watcher end first (they may still start or call a child)
    if t.name not in ("kova-bigproc-reap", "kova-bigproc-stop"):
      t.join(30)
  for bp in procs:
    if bp.proc is not None and not bp.exited.is_set():
      bp.stop("test_end")
      if not bp.exited.wait(10):
        bp.proc.kill()
        bp.exited.wait(5)


def _new(catch, event: str, fn, /, *a, **k) -> list[dict]:
  """The lines of event that fn(*a, **k) wrote from this thread (fn must not raise). Positional-only: k may hold a field 'event'."""
  me = threading.get_ident()
  before = len(catch.events(event, me))
  fn(*a, **k)
  return [dict(r.msg) for r in catch.events(event, me)[before:]]


def _raise(e: Exception):
  def f(*a, **k):
    raise e
  return f


class _SM(dict):
  valid = dict.fromkeys(sf.FRESH_INPUTS, True)
  logMonoTime = dict.fromkeys(sf.FRESH_INPUTS, 0)


def _sm(*, steering=False) -> _SM:
  """P, nothing engaged, fresh car inputs (clock_ns 0); steering: the driver holds the wheel."""
  return _SM(carControl=SimpleNamespace(latActive=False, longActive=False),
             carState=SimpleNamespace(standstill=True, steeringPressed=steering))


def _action(k: float, a: float):
  return log.ModelDataV2.Action(desiredCurvature=k, desiredAcceleration=a, shouldStop=False)


# ---- 1 every kova_smallfirst line ----------------------------------------------------------------------------------------------
def _phases_in_source() -> set[str]:
  """The phases small_first writes: the first argument of each self.log_line(...) in its source."""
  tree = ast.parse(Path(sf.__file__).read_text(encoding="utf-8"))
  return {n.args[0].value for n in ast.walk(tree) if isinstance(n, ast.Call) and isinstance(n.func, ast.Attribute)
          and n.func.attr == "log_line" and n.args and isinstance(n.args[0], ast.Constant)}


class _Clock:
  def __init__(self):
    self.t = 100.

  def __call__(self) -> float:
    return self.t


class _HereBig:
  """A big model in the loader thread (BIG_PROCESS off, the 18f40ca42 way): a warmup that can raise."""
  chestnut = True

  def __init__(self, fail: Exception | None = None):
    self.fail = fail

  def warmup(self):
    if self.fail is not None:
      raise self.fail


class _ChildBig(_HereBig):
  """The child's proxy as SmallFirst sees it: kova_child, the child's own run and answer times, the realtime request."""
  kova_child = True
  last_child_s, last_answer_s = 0.0101, 0.0112

  def kova_go_realtime(self):
    pass


def test_1_every_small_first_line_through_the_real_cloudlog(catch):
  clock = _Clock()
  first = sf.SmallFirst(True, clock=clock, clock_ns=lambda: 0)
  assert first.log_line is sf._cloudlog_line  # the default writer: nothing swapped

  def step(fn, want: list[str]) -> list[dict]:
    got = _new(catch, SF, fn)
    assert [ln["phase"] for ln in got] == want, (want, got)
    return got

  loader = threading.Thread(target=lambda: None)
  loader.start()
  step(lambda: first.begin(loader, lambda: None, None), ["small_loaded"])
  first.watcher.join(5)
  first.result, first.state = None, sf.LOADING  # (the watcher saw no model) still loading

  def loading():
    for i in range(25):
      clock.t += 0.05
      first.join(_action(0.001, 0.1), False, 3., frame_id=i, exec_s=0.03, drop_ratio=0.)
  step(loading, ["loading"])
  pre = []
  for model in (_HereBig(), _HereBig(RuntimeError("no")), _ChildBig(), _ChildBig(TimeoutError("late"))):
    pre += step(lambda m=model: first._pre_run(m), ["pre_run"])
  first.result = (_ChildBig(), 1.5, None)
  step(lambda: first.pick("small", _sm(steering=True), None, 0.), ["big_loaded", "deferred"])
  clock.t += 2.
  assert step(lambda: first.pick("small", _sm(), None, 0.), []) == [] and first.state == sf.BIG
  step(lambda: [first.join(_action(0.002, 0.2), True, 0.) for _ in range(first.frames)], ["handover", "joined"])
  first.state = sf.BIG
  step(lambda: first.pick(SimpleNamespace(chestnut=False), _sm(), None, 0.), ["fell_back"])  # the stock fallback
  second = sf.SmallFirst(True, clock=clock, clock_ns=lambda: 0)
  second.result = (None, 60., "load_timeout")
  step(lambda: second.pick("small", _sm(), None, 0.), ["big_failed"])

  lines = catch.lines(SF)
  assert {ln["phase"] for ln in lines} == _phases_in_source()  # every phase small_first writes, each through SwagLogger.event
  for r in catch.events(SF):
    assert r.levelno == logging.ERROR and r.msg["error"] is True and "log_failed" not in r.msg, r.msg
    filed = json.loads(catch.file.format(r))["msg"]  # as the swaglog file has it
    assert filed["event$s"] == SF and filed["error$b"] is True and filed["phase$s"] == r.msg["phase"]
  assert [p["run_error"] for p in pre] == [None, "RuntimeError", None, "TimeoutError"]  # the pre-run's exception: its own name
  assert [p["ok"] for p in pre] == [True, False, True, False]
  assert "child_ms" not in pre[0] and pre[2]["child_ms"] == [10.1] * sf.PRE_RUNS and pre[2]["judged"] == sf.PRE_RUN_TIMING


# ---- 2 every kova_bigproc line -------------------------------------------------------------------------------------------------
def _log_sites(module) -> list[tuple[int, str, list[str]]]:
  """Each place in module that writes a kova_bigproc line (_log(...), self.log(...), bp.log(...) with a phase): its line, the phase
  and its field names (for a **dict, the keys its function puts in that dict)."""
  tree = ast.parse(Path(module.__file__).read_text(encoding="utf-8"))
  sites, seen = [], set()
  for fn in ast.walk(tree):
    if not isinstance(fn, ast.FunctionDef):
      continue
    for node in ast.walk(fn):
      f = getattr(node, "func", None)
      if not (isinstance(node, ast.Call) and node.args and isinstance(node.args[0], ast.Constant) and isinstance(node.args[0].value, str)
              and ((isinstance(f, ast.Name) and f.id == "_log") or (isinstance(f, ast.Attribute) and f.attr == "log"))):
        continue
      if node.lineno in seen:
        continue
      seen.add(node.lineno)
      names: list[str] = []
      for kw in node.keywords:
        if kw.arg is not None:
          names.append(kw.arg)
        elif isinstance(kw.value, ast.Name):
          names += sorted({s.slice.value for s in ast.walk(fn) if isinstance(s, ast.Subscript) and isinstance(s.ctx, ast.Store)
                           and isinstance(s.value, ast.Name) and s.value.id == kw.value.id and isinstance(s.slice, ast.Constant)})
      sites.append((node.lineno, node.args[0].value, names))
  return sorted(sites)


@pytest.mark.parametrize("module, side, at_least", [(bmp, "modeld", 5), (bmw, "child", 12)], ids=["big_model_proc", "big_model_worker"])
def test_2_every_bigproc_line_through_the_real_cloudlog(catch, module, side, at_least):
  sites = _log_sites(module)
  assert len(sites) >= at_least, sites  # the reading of the code found them
  for line, phase, names in sites:
    fields = {n: f"{phase}:{n}" for n in names}
    got = _new(catch, BP, module._log, phase, **fields)
    assert len(got) == 1, (module.__name__, line, phase, names, got)
    msg = got[0]
    assert msg["phase"] == phase and msg["side"] == side and msg["error"] is True and "log_failed" not in msg, (line, msg)
    assert all(msg[n] == f"{phase}:{n}" for n in names), (line, msg)  # each field under its own name: none of a fixed name


def _worker():
  """big_model_worker.Worker in this process as the child makes it (its memory, its socket); the other end of the socket back."""
  fsz = bmp.frame_size(W, H)
  answer_at = -(-2 * fsz // mmap.PAGESIZE) * mmap.PAGESIZE
  size = answer_at + bmp.OUT_MAX
  fd = os.memfd_create("kova_logfix_1218_test", os.MFD_CLOEXEC)
  os.ftruncate(fd, size)
  here, there = socket.socketpair(socket.AF_UNIX, socket.SOCK_SEQPACKET)
  args = SimpleNamespace(fd_sock=there.detach(), fd_mem=fd, size=size, fsz=fsz, answer_at=answer_at, factory=FAKE, cam=f"{W}x{H}")
  return bmw.Worker(args), here


def _frame(fsz: int, i: int = 0):
  rng = np.random.default_rng(1218 + i)
  frames = {k: SimpleNamespace(data=rng.integers(0, 256, fsz, dtype=np.uint8)) for k in ("img", "big_img")}
  tf = {k: np.eye(3, dtype=np.float32) for k in ("img", "big_img")}
  inputs = {"desire_pulse": np.zeros(8, dtype=np.float32), "traffic_convention": np.array([1., 0.]),
            "action_t": np.array([0.3, 0.6], dtype=np.float32)}
  return frames, tf, inputs


def test_2_the_childs_failure_lines_through_its_own_steps(catch, monkeypatch):
  """The worker's own steps in this process (the child runs the same code): a build that fails, an unknown call, a run that fails,
  a memory save that fails - each one 'failed' line with its step and why, the worker still answering; then STOP."""
  monkeypatch.setitem(sys.modules, "tinygrad.runtime.ops_amd", SimpleNamespace(AMDDevice=SimpleNamespace()))  # no eGPU here
  w, here = _worker()
  try:
    monkeypatch.setenv("KOVA_FAKEBIG_LOAD_FAIL", "1")
    failed = _new(catch, BP, w.build)
    monkeypatch.delenv("KOVA_FAKEBIG_LOAD_FAIL")
    loaded = _new(catch, BP, w.build)
    unknown = _new(catch, BP, w.on_call, "NOPE", 1, None)
    model = w.model
    w.model = SimpleNamespace(vision_input_names=model.vision_input_names, run=_raise(ValueError("bad frame")))
    run_failed = _new(catch, BP, w.on_run, 2, {"tf": {}, "in": {}, "smu": False})
    w.model, w.backup = model, SimpleNamespace(save=_raise(MemoryError("no room")))
    _, tf, inputs = _frame(w.args.fsz)
    save_failed = _new(catch, BP, w.on_run, 3, {"tf": tf, "in": inputs, "smu": False})
    answers = [pickle.loads(here.recv(1 << 16))[:3] for _ in range(5)]
    here.send(pickle.dumps(("STOP", 0, None)))
    stop = _new(catch, BP, w.loop)
  finally:
    here.close()
    w.sock.close()  # (its memory goes with the test: w.frames still maps it)
  assert answers == [("LOADED", 0, "ERROR"), ("LOADED", 0, "OK"), ("NOPE", 1, "ERROR"), ("RUN", 2, "ERROR"), ("RUN", 3, "OK")]
  assert [(ln["phase"], ln["step"]) for ln in failed] == [("failed", "build")] and "no target for AMD" in failed[0]["why"]
  assert failed[0]["tb"]
  assert [ln["phase"] for ln in loaded] == ["loaded"]
  assert [(ln["phase"], ln["step"]) for ln in unknown] == [("failed", "nope")] and "unknown call NOPE" in unknown[0]["why"]
  assert [(ln["phase"], ln["step"], ln["seq"]) for ln in run_failed] == [("failed", "run", 2)] and "bad frame" in run_failed[0]["why"]
  assert [(ln["phase"], ln["step"]) for ln in save_failed] == [("failed", "save")] and "no room" in save_failed[0]["why"]
  assert [ln["phase"] for ln in stop] == ["stop"]
  for ln in failed + loaded + unknown + run_failed + save_failed + stop:
    assert ln["side"] == "child" and ln["error"] is True and "log_failed" not in ln, ln


# ---- 3 modeld's loading block with the default line writer: loaded, pre-runs, hand-over -----------------------------------------
def _loading(monkeypatch, model_state):
  """modeld.main()'s loading part as it is in modeld.py (the old test's fakes for modeld's own steps, its cloudlog the real one), the
  switch on, an eGPU; small_first's line writer as it is. model_state None: the old test's stand-in (built here, no child)."""
  from openpilot.kovapilot.tests import test_small_model_first_1217 as tsm
  rec = tsm.Rec()
  monkeypatch.setattr(sf, "small_model_first_running", lambda params: True)
  ns = {"time": time, "threading": threading, "cloudlog": cloudlog, "CHESTNUT": True, "params": tsm.FakeParams(rec),
        "kova_models": tsm.FakeModels(rec), "kova_small_first": sf, "LONG_SMOOTH_SECONDS": 0.3, "BIG_MODEL_TIMEOUT": 60,
        "ModelState": tsm.Loads(rec) if model_state is None else model_state, "cam_w": 1928, "cam_h": 1208,
        "modeld_pkl_path": lambda c: tsm.BIG if c else tsm.SMALL, "wait_for_chestnut": lambda: rec.add("wait_for_chestnut"),
        "StateBackup": SimpleNamespace(build=lambda m: rec.add("StateBackup.build", m.chestnut) or object())}
  exec(tsm._loading_source(), ns)
  return ns["_block"](), rec


def _fake_big(where: str):
  if where == "child":
    from openpilot.kovapilot.tests import big_model_fakes_1217 as fakes
    return fakes.FakeBig  # a class a fresh process can name: built and run in the child
  return None


def _hand_over(first, small):
  """P, nothing engaged: the hand-over at once, then the first big frame (the hand-over line)."""
  first.clock_ns = lambda: 0
  assert first.pick(small, _sm(), None, 0.) is first.big and first.state == sf.BIG
  first.join(_action(0.002, 0.1), True, 0.)


@pytest.mark.parametrize("where", ["here", "child"])
def test_3_loaded_pre_runs_hand_over_with_the_real_cloudlog(catch, monkeypatch, pidfile, made, where):
  monkeypatch.setattr(sf, "PRE_RUN_MAX_S", 2.0)  # the worker: a round trip to a fresh child, not a comma frame
  out, _ = _loading(monkeypatch, _fake_big(where))
  first = out["small_first"]
  assert first.enabled and first.log_line is sf._cloudlog_line
  first.watcher.join(60)
  assert first.result is not None and first.result[2] is None, first.result  # no watch_failed, no failure
  assert WATCH_FAILED not in catch.texts() and "big model load failed" not in catch.texts()
  big = first.result[0]
  assert hasattr(big, "kova_child") is (where == "child")
  _hand_over(first, out["small_model"])
  lines = catch.lines(SF)
  phases = [ln["phase"] for ln in lines]
  assert phases.count("small_loaded") == 1 and phases.count("pre_run") == 1 and phases.count("big_loaded") == 1
  assert phases.count("handover") == 1 and "big_failed" not in phases and "log_failed" not in str(lines)
  pre = lines[phases.index("pre_run")]
  assert pre["ok"] is True and pre["run_error"] is None and len(pre["ms"]) == sf.PRE_RUNS
  assert lines[phases.index("handover")]["reason"] == "not_engaged"
  if where == "child":
    assert pre["judged"] == "child" and len(pre["child_ms"]) == sf.PRE_RUNS
    frames, tf, inputs = _frame(big.frame_copy_size)
    assert set(big.run(frames, tf, inputs)) == {"a", "b"}  # the child answers a frame after the hand-over
    procs = [ln["phase"] for ln in catch.lines(BP)]
    assert procs[:2] == ["spawned", "loaded"], procs  # big_model_proc's own lines (modeld's side), through the real cloudlog
    pid, start = big.kova_pid, bmp.proc_start_time(big.kova_pid)
    first.proc.stop("test_end")
    assert first.proc.exited.wait(10) and first.proc.returncode == 0
    assert bmp.proc_start_time(pid) != start and not os.path.exists(pidfile)  # ended, reaped, no pid file
    assert "ended" in [ln["phase"] for ln in catch.lines(BP)]


# ---- 4 cloudlog.event raising: no writer raises, a short line instead, the flow still hands over ---------------------------------
def test_4_the_writers_never_raise(catch, monkeypatch):
  monkeypatch.setattr(cloudlog, "event", _raise(RuntimeError("the log is down")))
  sf._cloudlog_line("pre_run", {"ms": [1.0], "run_error": None})
  sf._cloudlog_line("handover", {"event": 1, "phase": 2, "error": 3, "side": 4})
  bmp._log("spawned", pid=1, event=1, side=2, error=3)
  bmw._log("failed", step="build", why="x", error="y")
  assert catch.events(SF) == [] and catch.events(BP) == []  # nothing went, nothing raised


def test_4_a_short_line_when_the_whole_one_fails(catch, monkeypatch):
  real = cloudlog.event

  def only_short(event, *a, **k):
    if "log_failed" not in k:
      raise ValueError("cannot write that")
    return real(event, *a, **k)
  monkeypatch.setattr(cloudlog, "event", only_short)
  got = _new(catch, SF, sf._cloudlog_line, "big_failed", {"reason": "load_failed"})
  got += _new(catch, BP, bmp._log, "ended", pid=1, code=0)
  got += _new(catch, BP, bmw._log, "stop", frames=1)
  assert [(g["event"], g["phase"], g.get("side"), g["error"], g["log_failed"]) for g in got] == [
    (SF, "big_failed", None, True, "ValueError"), (BP, "ended", "modeld", True, "ValueError"), (BP, "stop", "child", True, "ValueError")]


def test_4_a_field_of_a_fixed_name_keeps_its_value(catch):
  got = _new(catch, SF, sf._cloudlog_line, "pre_run", {"error": "E", "phase": "P", "event": "V", "side": "S", "ms": [1.0]})
  assert len(got) == 1 and got[0]["phase"] == "pre_run" and got[0]["error"] is True and "log_failed" not in got[0]
  assert (got[0]["error_field"], got[0]["phase_field"], got[0]["event_field"], got[0]["side_field"]) == ("E", "P", "V", "S")
  got = _new(catch, BP, bmp._log, "spawned", pid=7, side="S", error="E", event="V")
  assert len(got) == 1 and (got[0]["side"], got[0]["error"], got[0]["pid"]) == ("modeld", True, 7)
  assert (got[0]["side_field"], got[0]["error_field"], got[0]["event_field"]) == ("S", "E", "V")
  got = _new(catch, BP, bmw._log, "failed", step="run", error="E", side="S", event="V")
  assert len(got) == 1 and (got[0]["side"], got[0]["error"], got[0]["step"]) == ("child", True, "run")
  assert (got[0]["side_field"], got[0]["error_field"], got[0]["event_field"]) == ("S", "E", "V")


def test_4_a_value_the_real_handlers_cannot_write(catch):
  """No stand-in: a dict with tuple keys cannot go into the swaglog socket's JSON (that handler raises out of cloudlog.event)."""
  got = _new(catch, SF, sf._cloudlog_line, "handover", {"odd": {(1, 2): 3}})
  assert len(got) == 1 and got[0]["phase"] == "handover"  # the whole line, or (the socket handler raised) the short one
  got = _new(catch, BP, bmp._log, "late", odd={(1, 2): 3})
  assert len(got) == 1 and got[0]["phase"] == "late"


@pytest.mark.parametrize("where", ["here", "child"])
def test_4_the_flow_hands_over_while_the_log_raises(catch, monkeypatch, pidfile, made, where):
  monkeypatch.setattr(sf, "PRE_RUN_MAX_S", 2.0)
  monkeypatch.setattr(cloudlog, "event", _raise(TypeError("SwagLogger.event() got multiple values for keyword argument 'error'")))
  out, _ = _loading(monkeypatch, _fake_big(where))
  first = out["small_first"]
  first.watcher.join(60)
  assert first.result is not None and first.result[2] is None, first.result
  assert WATCH_FAILED not in catch.texts() and "big model load failed" not in catch.texts()
  _hand_over(first, out["small_model"])
  if where == "child":
    frames, tf, inputs = _frame(first.big.frame_copy_size)
    assert set(first.big.run(frames, tf, inputs)) == {"a", "b"}
  assert catch.events(SF) == [] and catch.events(BP) == []  # every line raised inside and was dropped
