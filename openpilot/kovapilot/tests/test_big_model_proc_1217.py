"""KOVA kova_carrotproc_1217: the big model in a child process (kovapilot/models/big_model_proc.py, big_model_worker.py).

janpoo 12/17 22:14:31 'carrot의 방식대로', 22:31:57 'A', 23:26:53 '추천대로' (D1 B since no core is free, D2 A 0.100 s, D3 A, D4 A).
Real child processes (fresh interpreters) building FakeBig (pure numpy, knobs by env) or, where the worker's CPU models and comma
1.0's tinygrad are there, the stock ModelState on the CPU: spawn, LOADED, the answer, the seq, late, killed, stopped, modeld gone
first, no eGPU and no tinygrad flags touched in modeld, off = no child, the hand-over flow through SmallFirst, and the child's output
bitwise the same as the same model run here.
KOVA: 진짜 자식 프로세스로 — 띄움·알림·답·seq·늦음·죽음·멈춤·부모 먼저 죽음·eGPU/설정 손 0·끔=자식 0·넘김 흐름·같은 출력(bitwise).
"""
import json
import os
import signal
import subprocess
import sys
import textwrap
import time
from types import SimpleNamespace

import numpy as np
import pytest

from openpilot.kovapilot.models import big_model_proc as bmp
from openpilot.kovapilot.models import small_first as sf
from openpilot.kovapilot.tests import big_model_fakes_1217 as fakes

FAKE = "openpilot.kovapilot.tests.big_model_fakes_1217:FakeBig"
CPU = "openpilot.kovapilot.tests.big_model_fakes_1217:CpuModelState"
W, H = 1344, 760  # the comma mici cameras (kova_smallperf_1217 1절)
FSZ = bmp.frame_size(W, H)
RNG = np.random.default_rng(1217)
needs_modeld = pytest.mark.skipif(not fakes.modeld_importable(),
                                  reason="modeld.py needs comma 1.0's tinygrad (tinygrad.codegen.compile); the test kit's .venv tinygrad is older")


@pytest.fixture
def pidfile(tmp_path, monkeypatch):
  path = str(tmp_path / "child.json")
  monkeypatch.setattr(bmp, "PIDFILE", path)
  return path


@pytest.fixture
def lines(monkeypatch):
  got = []
  monkeypatch.setattr(bmp, "_log", lambda phase, **f: got.append((phase, f)))
  return got


def _children() -> list[int]:
  me, out = os.getpid(), []
  for d in os.listdir("/proc"):
    if d.isdigit():
      try:
        with open(f"/proc/{d}/stat", "rb") as f:
          data = f.read()
        if int(data[data.rindex(b")") + 2:].split()[1]) == me:
          out.append(int(d))
      except Exception:
        pass
  return out


def _gone(pid: int, start: int | None, wait: float = 5.) -> bool:
  end = time.monotonic() + wait
  while time.monotonic() < end:
    if bmp.proc_start_time(pid) != start:
      return True
    time.sleep(0.02)
  return bmp.proc_start_time(pid) != start


def _start(spec=FAKE, pidfile=None, w=W, h=H, **kw):
  bp = bmp.BigProcess(spec, w, h, pidfile=pidfile or bmp.PIDFILE, log=kw.pop("log", lambda phase, **f: None))
  bp.start()
  return bp


def _frame_inputs(i: int, fsz: int = FSZ):
  frames = {"img": SimpleNamespace(data=RNG.integers(0, 256, fsz, dtype=np.uint8)),
            "big_img": SimpleNamespace(data=RNG.integers(0, 256, fsz, dtype=np.uint8))}
  tf = {"img": np.eye(3, dtype=np.float32) * (1 + i), "big_img": np.eye(3, dtype=np.float32) * (2 + i)}
  desire = np.zeros(8, dtype=np.float32)
  if i % 7 == 3:
    desire[1 + i % 5] = 1
  tc = np.zeros(2)
  tc[i % 2] = 1
  inputs = {"desire_pulse": desire, "traffic_convention": tc, "action_t": np.array([0.3, 0.6], dtype=np.float32)}
  return frames, tf, inputs


def _stop_and_wait(bp, reason="test") -> int:
  bp.stop(reason)
  assert bp.exited.wait(5), "the child did not end"
  return bp.returncode


# ---- the child -----------------------------------------------------------------------------------------------------------------
@needs_modeld
def test_factory_spec_of_the_stock_model_state():
  import openpilot.selfdrive.modeld.modeld as modeld
  assert bmp.factory_spec(modeld.ModelState) == "openpilot.selfdrive.modeld.modeld:ModelState"


def test_factory_spec():
  assert bmp.factory_spec(fakes.FakeBig) == FAKE
  assert bmp.factory_spec(lambda w, h, c: None) is None  # a stand-in that only lives here: built here, as before
  assert bmp.factory_spec(fakes.FakeBig(W, H, True)) is None

  def local(w, h, c):
    return None
  assert bmp.factory_spec(local) is None


def test_spawn_loaded_answers_stop_no_zombie_no_shm(pidfile, lines):
  shm_before = sorted(os.listdir("/dev/shm"))
  bp = _start(pidfile=pidfile, log=bmp._log)
  pid, start = bp.proc.pid, bmp.proc_start_time(bp.proc.pid)
  assert json.load(open(pidfile)) == {"pid": pid, "start": start, "ppid": os.getpid()}
  proxy = bp.wait_loaded(30)
  assert proxy.chestnut and proxy.vision_input_names == ("img", "big_img") and proxy.output_slices == {"a": slice(0, 4), "b": slice(4, 9)}
  ref = fakes.FakeBig(W, H, True)
  for i in range(30):
    frames, tf, inputs = _frame_inputs(i)
    got = proxy.run(frames, tf, {k: v.copy() for k, v in inputs.items()})
    want = ref.run(frames, tf, inputs)
    assert got.keys() == want.keys() and all(np.array_equal(got[k], want[k]) and got[k].dtype == want[k].dtype for k in want)
  assert bp.seq == 30
  assert _stop_and_wait(bp) == 0
  assert _gone(pid, start) and pid not in _children()  # reaped: no zombie
  assert not os.path.exists(pidfile)  # removed with the reap
  assert sorted(os.listdir("/dev/shm")) == shm_before  # memfd: nothing named
  assert [p for p, _ in lines] == ["spawned", "loaded", "ended"]


def test_a_late_answer_is_dropped_by_its_seq(pidfile, monkeypatch):
  monkeypatch.setenv("KOVA_FAKEBIG_RUN_S", "0.3")
  monkeypatch.setenv("KOVA_FAKEBIG_SLOW_FROM", "2")
  bp = _start(pidfile=pidfile)
  proxy = bp.wait_loaded(30)
  frames, tf, inputs = _frame_inputs(0)
  proxy.run(frames, tf, inputs)  # the first frame (FIRST_FRAME_WAIT_S)
  t0 = time.monotonic()
  with pytest.raises(RuntimeError, match="late"):
    proxy.run(frames, tf, inputs)
  assert bmp.FRAME_WAIT_S <= time.monotonic() - t0 < bmp.FRAME_WAIT_S + 0.08
  # the next call reads the late RUN answer first and drops it (another seq), then gets its own
  _, seq, status, *_ = bp.call("WARMUP", None, 2.)
  assert (seq, status) == (bp.seq, "OK")
  _stop_and_wait(bp)


def test_the_first_frame_after_the_hand_over_waits_longer(pidfile, monkeypatch):
  monkeypatch.setenv("KOVA_FAKEBIG_RUN_S", "0.2")
  bp = _start(pidfile=pidfile)
  proxy = bp.wait_loaded(30)
  frames, tf, inputs = _frame_inputs(0)
  proxy.run(frames, tf, inputs)  # 0.2 s: within FIRST_FRAME_WAIT_S
  with pytest.raises(RuntimeError, match="late"):
    proxy.run(frames, tf, inputs)  # 0.2 s > FRAME_WAIT_S 0.100 (D2 A)
  _stop_and_wait(bp)


def test_killed_while_loading_fails_the_load_fast(pidfile, monkeypatch):
  monkeypatch.setenv("KOVA_FAKEBIG_LOAD_S", "20")
  bp = _start(pidfile=pidfile)
  time.sleep(0.3)
  os.kill(bp.proc.pid, signal.SIGKILL)  # the PID this test started
  t0 = time.monotonic()
  with pytest.raises(RuntimeError, match="ended"):
    bp.wait_loaded(30)
  assert time.monotonic() - t0 < 2.
  assert bp.exited.wait(5) and bp.returncode == -signal.SIGKILL


def test_load_failure_comes_back_with_its_reason(pidfile, monkeypatch):
  monkeypatch.setenv("KOVA_FAKEBIG_LOAD_FAIL", "1")
  bp = _start(pidfile=pidfile)
  with pytest.raises(RuntimeError, match="no target for AMD"):
    bp.wait_loaded(30)
  assert bp.exited.wait(5)


def test_killed_after_the_hand_over_raises_at_once(pidfile):
  bp = _start(pidfile=pidfile)
  proxy = bp.wait_loaded(30)
  frames, tf, inputs = _frame_inputs(0)
  proxy.run(frames, tf, inputs)
  os.kill(bp.proc.pid, signal.SIGKILL)
  assert bp.exited.wait(5)
  t0 = time.monotonic()
  with pytest.raises(RuntimeError, match="ended"):
    proxy.run(frames, tf, inputs)
  assert time.monotonic() - t0 < 0.05


def test_dies_by_itself_mid_run(pidfile, monkeypatch):
  monkeypatch.setenv("KOVA_FAKEBIG_DIE_AT", "3")
  bp = _start(pidfile=pidfile)
  proxy = bp.wait_loaded(30)
  frames, tf, inputs = _frame_inputs(0)
  proxy.run(frames, tf, inputs)
  proxy.run(frames, tf, inputs)
  with pytest.raises(RuntimeError, match="ended"):
    proxy.run(frames, tf, inputs)
  assert bp.exited.wait(5) and bp.returncode == 9


def test_stopped_child_is_late_then_killed_by_its_pid(pidfile):
  bp = _start(pidfile=pidfile)
  proxy = bp.wait_loaded(30)
  frames, tf, inputs = _frame_inputs(0)
  proxy.run(frames, tf, inputs)
  os.kill(bp.proc.pid, signal.SIGSTOP)
  with pytest.raises(RuntimeError, match="late"):
    proxy.run(frames, tf, inputs)
  t0 = time.monotonic()
  bp.stop("fell_back")  # never waits
  assert time.monotonic() - t0 < 0.05
  assert bp.exited.wait(5) and bp.returncode in (-signal.SIGTERM, -signal.SIGKILL)  # STOP cannot reach a stopped process
  assert bmp.STOP_WAIT_S - 0.05 <= time.monotonic() - t0 < 2 * bmp.STOP_WAIT_S + 1.


def test_a_nan_frame_comes_back_as_from_modelstate(pidfile, monkeypatch):
  from openpilot.kovapilot.models.output_hold import OutputHold, StateBackup
  monkeypatch.setenv("KOVA_FAKEBIG_NAN_AT", "2")
  bp = _start(pidfile=pidfile)
  proxy = bp.wait_loaded(30)
  assert StateBackup.build(proxy) is None  # FakeBig keeps no memory: no copy in the child, a NaN frame switches as before
  got = []
  hold = OutputHold(log=got.append)
  frames, tf, inputs = _frame_inputs(0)
  assert hold.run(proxy, frames, tf, inputs) is not None
  with pytest.raises(RuntimeError, match=r"^model output not finite$"):
    hold.run(proxy, frames, tf, inputs)
  assert hold.nans == 1 and len(got) == 1 and got[0].startswith("kova_bigmodelnan switch ")
  line = json.loads(got[0].split(" ", 2)[2])
  assert line["nan"] == 9 and line["why"][0] == "no_backup" and line["usb_err"] is None  # modeld read no eGPU word
  _stop_and_wait(bp)


def test_modeld_gone_first_the_child_ends(tmp_path):
  """A stand-in modeld (its own python) starts the child, the test kills that modeld (SIGKILL): the child ends by itself."""
  out = tmp_path / "pids.json"
  code = textwrap.dedent(f"""
    import json, os, time
    from openpilot.kovapilot.models import big_model_proc as bmp
    bp = bmp.BigProcess({FAKE!r}, {W}, {H}, pidfile={str(tmp_path / 'c.json')!r}, log=lambda *a, **k: None)
    bp.start(); bp.wait_loaded(30)
    json.dump({{"child": bp.proc.pid, "start": bmp.proc_start_time(bp.proc.pid)}}, open({str(out)!r}, "w"))
    time.sleep(60)
  """)
  parent = subprocess.Popen([sys.executable, "-c", code], env=dict(os.environ, PYTHONPATH=os.pathsep.join(p or os.getcwd() for p in sys.path)))
  try:
    end = time.monotonic() + 30
    while not out.exists() and time.monotonic() < end:
      time.sleep(0.05)
    rec = json.loads(out.read_text())
    assert bmp.proc_start_time(rec["child"]) == rec["start"]
    parent.kill()  # the PID this test started
    parent.wait(5)
    assert _gone(rec["child"], rec["start"], 5.), "an orphan big model process"
  finally:
    if parent.poll() is None:
      parent.kill()
      parent.wait(5)


def test_a_child_of_a_modeld_before_still_alive_means_none(pidfile, lines):
  me = os.getpid()
  json.dump({"pid": me, "start": bmp.proc_start_time(me), "ppid": 1}, open(pidfile, "w"))
  before = _children()
  with pytest.raises(RuntimeError, match="previous_child_alive"):
    _start(pidfile=pidfile, log=bmp._log)
  assert _children() == before and lines[0][0] == "previous_child_alive"
  json.dump({"pid": me, "start": 1, "ppid": 1}, open(pidfile, "w"))  # not that process any more: the stale file goes
  assert bmp.previous_child_alive(pidfile) is None and not os.path.exists(pidfile)


def test_modeld_opens_no_egpu_and_keeps_its_tinygrad_flags(pidfile):
  from tinygrad.device import Device
  from tinygrad.helpers import ContextVar
  before = {k: v.value for k, v in ContextVar._cache.items()}
  had_property = "value" in ContextVar.__dict__
  bp = _start(pidfile=pidfile)
  proxy = bp.wait_loaded(30)
  proxy.warmup()
  for i in range(5):
    proxy.run(*_frame_inputs(i))
  _stop_and_wait(bp)
  assert "AMD" not in Device._opened_devices
  assert {k: v.value for k, v in ContextVar._cache.items()} == before
  assert ("value" in ContextVar.__dict__) == had_property  # big_model_proc never installs own_flags


@needs_modeld
def test_the_egpu_metrics_come_from_the_child(pidfile, monkeypatch):
  monkeypatch.setenv("KOVA_FAKEBIG_SMU", "1")
  import openpilot.selfdrive.modeld.modeld as modeld
  sent = []
  cs = modeld.ChestnutGpuState(SimpleNamespace(send=lambda name, msg: sent.append(msg)), False)
  first = sf.SmallFirst(True)
  first.gpu_state(cs)
  bp = _start(pidfile=pidfile)
  first.big = proxy = bp.wait_loaded(30)
  proxy.kova_gpu = cs
  cs.big, cs.sends = True, 0  # the hand-over
  for i in range(3):
    proxy.run(*_frame_inputs(i), after_enqueue=cs.send)
  _stop_and_wait(bp)
  assert [m.valid for m in sent] == [True, True, True]
  assert cs.metrics == {"tempC": 51.0, "powerDrawW": 30.}  # read once (sends 1), as the stock send reads
  assert sent[0].chestnutGpuState.tempC == 51.0 and sent[2].chestnutGpuState.tempC == 51.0


def test_off_no_child(pidfile, monkeypatch):
  before = _children()
  m = sf.SmallFirst(False).big_model(fakes.FakeBig, W, H)
  assert isinstance(m, fakes.FakeBig)
  monkeypatch.setattr(sf, "BIG_PROCESS", False)
  m = sf.SmallFirst(True).big_model(fakes.FakeBig, W, H)
  assert isinstance(m, fakes.FakeBig) and _children() == before
  cs = SimpleNamespace(send=lambda: None)
  send = cs.send
  sf.SmallFirst(False).gpu_state(cs)
  assert cs.send is send


# ---- the hand-over flow through SmallFirst (modeld's loading block with the child) ------------------------------------------------
def test_on_the_child_loads_pre_runs_hands_over_and_ends_on_a_fallback(pidfile, monkeypatch):
  """modeld's loading block as it is (the old test's runner), its ModelState a class a fresh process can name: the big one is built
  in the child, the parent's steps as before, the pre-runs judged on the child's own run (their round trips logged), the hand-over
  moves the child, a fallback ends it."""
  from openpilot.kovapilot.tests import test_small_model_first_1217 as tsm
  monkeypatch.setattr(sf, "PRE_RUN_MAX_S", 2.0)  # the worker: a round trip to a fresh child, not a comma frame
  monkeypatch.setattr(tsm, "Loads", lambda rec, big_fails=False: fakes.FakeBig)
  out, rec, _, got = tsm.run_loading(monkeypatch, switch=True)
  first = out["small_first"]
  first.watcher.join(60)
  assert first.result is not None and first.result[2] is None, first.result
  proxy = first.result[0]
  assert hasattr(proxy, "kova_child") and first.proc is proxy.kova_child and isinstance(out["small_model"], fakes.FakeBig)
  assert first.proc.pidfile == pidfile  # the module's PIDFILE as it is when the child is made
  pre = [f for p, f in got if p == "pre_run"][0]
  assert len(pre["ms"]) == 5 and len(pre["child_ms"]) == 5 and pre["ok"]
  assert all(c <= m for c, m in zip(pre["child_ms"], pre["ms"], strict=True))  # the child's run is inside the round trip
  assert pre["judged"] == "child"  # kova_carrotfinal_1218 (⑦ B): the default, through modeld's loading block
  assert ("wait_for_chestnut",) in rec and ("check_big", "big_driving_tinygrad.pkl") in rec  # in modeld, as before
  assert rec[-2:] == [("big_end", True, False), ("start_hashes",)]

  class SM(dict):
    valid = dict.fromkeys(sf.FRESH_INPUTS, True)
    logMonoTime = dict.fromkeys(sf.FRESH_INPUTS, 0)
  sm = SM(carControl=SimpleNamespace(latActive=False, longActive=False), carState=SimpleNamespace(standstill=True, steeringPressed=False))
  first.clock_ns = lambda: 0
  small = out["small_model"]
  assert first.pick(small, sm, None, 0.) is proxy and first.state == sf.BIG and proxy.kova_rt  # P, nothing engaged: at once
  proxy.run(*_frame_inputs(0, proxy.frame_copy_size))
  pid, start = proxy.kova_pid, bmp.proc_start_time(proxy.kova_pid)
  assert first.pick(small, sm, None, 0.) is small and first.state == sf.DONE  # modeld's stock fallback put the small model back
  assert _gone(pid, start, 5.) and first.proc.stop_reason == "fell_back"


# ---- the pre-runs with the child: judged on the child's own run (⑦ B, kova_carrotfinal_1218) or, by one constant, on the round trip
# (K1-d) or until the answer --------------------------------------------------------------------------------------------------------
class _PreRunProxy:
  kova_child = True

  def __init__(self, wall_s, answer_s, child_s):
    self.wall_s, self.last_answer_s, self.last_child_s = wall_s, answer_s, child_s

  def warmup(self):
    time.sleep(self.wall_s)


@pytest.mark.parametrize("timing, ok", [("round_trip", False), ("answer", True), ("child", True)])
def test_pre_run_timing(monkeypatch, timing, ok):
  monkeypatch.setattr(sf, "PRE_RUN_TIMING", timing)
  got = []
  first = sf.SmallFirst(True, log_line=lambda phase, fields: got.append((phase, fields)))
  seconds, error = first._pre_run(_PreRunProxy(0.06, 0.045, 0.044))  # this thread woke 15 ms after the answer
  assert sf.pre_run_ok(seconds, error) is ok and error is None
  line = got[0][1]
  assert line["ok"] is ok and line["child_ms"] == [44.0] * 5 and line["answer_ms"] == [45.0] * 5 and all(m >= 60. for m in line["ms"])
  assert ("judged" in line) is (timing != "round_trip")


class _InThread:
  """A big model in the loader thread (BIG_PROCESS False, the 18f40ca42 way): no child, no child times."""
  def warmup(self):
    time.sleep(0.06)


def test_pre_run_timing_default_is_the_childs_own_run():
  """kova_carrotfinal_1218 (janpoo 12/18 05:27:29 '다 하고' = the parent's ⑦ B): by default a pre-run with the child is judged on the
  child's own run, the round trip still in the line; a child over 50 ms still keeps the big model out; without a child (the thread
  way) the round trip as before. The limit and the counts as they were."""
  assert sf.PRE_RUN_TIMING == "child" and sf.PRE_RUN_MAX_S == 0.050 and sf.PRE_RUNS == 5 and sf.PRE_RUN_CHECKED == 3
  got = []
  first = sf.SmallFirst(True, log_line=lambda phase, fields: got.append((phase, fields)))
  seconds, error = first._pre_run(_PreRunProxy(0.06, 0.045, 0.044))  # the round trip 60 ms, the child's own run 44 ms
  line = got[-1][1]
  assert sf.pre_run_ok(seconds, error) and error is None
  assert line["judged"] == "child" and line["ok"] is True and all(m >= 60. for m in line["ms"]) and line["child_ms"] == [44.0] * 5
  seconds, error = first._pre_run(_PreRunProxy(0.06, 0.053, 0.052))  # the child's own run 52 ms
  assert not sf.pre_run_ok(seconds, error) and got[-1][1]["judged"] == "child" and got[-1][1]["ok"] is False
  seconds, error = first._pre_run(_InThread())  # no child: what this thread sees, as before
  line = got[-1][1]
  assert not sf.pre_run_ok(seconds, error) and line["ok"] is False and "judged" not in line and "child_ms" not in line


# ---- the stock ModelState on the CPU: the child's output is the in-process one, bitwise -----------------------------------------
cpu = pytest.mark.skipif(not fakes.cpu_models_ready(),
                         reason="the worker CPU models (KOVA_BIGM_MODELS) and comma 1.0's tinygrad (Tensor.export; the models are built with it) are not here")


@cpu
def test_cpu_child_is_bitwise_the_model_run_here(pidfile, monkeypatch):
  from openpilot.kovapilot.models.output_hold import StateBackup
  w, h = 1928, 1208
  fsz = bmp.frame_size(w, h)
  # the worker CPU runs a frame in about 0.3 s: the waits of a comma frame (D2 A) are the FakeBig tests' part
  for name in ("FRAME_WAIT_S", "FIRST_FRAME_WAIT_S", "CALL_WAIT_S"):
    monkeypatch.setattr(bmp, name, 30.)
  fakes.cpu_patches(monkeypatch.setattr)
  import openpilot.selfdrive.modeld.modeld as modeld
  here = modeld.ModelState(w, h, True)
  here.warmup()
  here_backup = StateBackup.build(here)
  bp = bmp.BigProcess(CPU, w, h, pidfile=pidfile)
  bp.start()
  proxy = bp.wait_loaded(120)
  proxy.warmup()
  backup = StateBackup.build(proxy)
  assert isinstance(backup, bmp.RemoteBackup) and backup.float_names == here_backup.float_names
  rng = np.random.default_rng(5)
  for i in range(12):
    frames = {k: SimpleNamespace(data=rng.integers(0, 256, fsz, dtype=np.uint8)) for k in ("img", "big_img")}
    tf = {k: (np.eye(3) + rng.normal(0, 0.01, (3, 3))).astype(np.float32) for k in ("img", "big_img")}
    desire = np.zeros(8, dtype=np.float32)
    desire[i % 8] = float(i % 3 == 0)
    inputs = {"desire_pulse": desire, "traffic_convention": np.array([1., 0.]), "action_t": np.array([0.3, 0.6], dtype=np.float32)}
    got = proxy.run(frames, tf, {k: v.copy() for k, v in inputs.items()})
    want = here.run(frames, tf, inputs)
    here_backup.save()
    assert got.keys() == want.keys()
    for k in want:
      assert np.asarray(got[k]).tobytes() == np.asarray(want[k]).tobytes(), (i, k)
  t1, t2 = {}, {}
  assert backup.check(False, t1)[:2] == here_backup.check(False, t2)[:2]
  backup.restore_desire()
  _stop_and_wait(bp)
