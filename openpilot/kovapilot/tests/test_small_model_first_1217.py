"""kova_smallfirst_1217: the small model first, the big model taken over at a standstill or with nothing engaged (janpoo 12/17
08:08:24 D1~D5, D2 = B 09:17:12 'B 로만 진행해').

1 off: modeld's loading (order, Params, the model record) and what it sends as before; 2 on: the small model's modelV2 first, the
big model behind (no waiting); 3 the hand-over only by B: a full standstill or nothing engaged (also moving), never while engaged
and moving (rolling too) or while the driver steers or with stale car inputs; 4 the join: the curvature and the acceleration (and
shouldStop) go on from the small model's frame before and reach the big model's in 2 s, our additions on top, the return still
overwrites; at a standstill the held curvature (nothing to join, a stock start); 5 a big model failure, a time-out or a slow
pre-run: the small model goes on, no bigModelFailed; 6 a big model error after the hand-over: the stock way back to the small
model; 7 selfdrived: on, the small model's modelV2 does not wait on the big model (no bigModelLoading), modeldLagging and the comm
checks stay; off as before. Fake models, a fake clock, no model runs.
KOVA: 작은 모델 먼저 시험 — 가짜 모델·가짜 시계(실제 모델 실행 0). 끈 때 지금과 같음 · 켠 때 작은 모델 먼저 · 넘김 조건 B · 이어
붙이기(곡률·가속·정차 판단) · 큰 모델 실패 · 넘긴 뒤 오류 · selfdrived.
"""
import itertools
import math
import threading
from collections import defaultdict
from pathlib import Path
from types import SimpleNamespace

import pytest

import openpilot.cereal.messaging as messaging
from opendbc.car.structs import car
from openpilot.cereal import log
from openpilot.common.realtime import DT_MDL
from openpilot.kovapilot.addon import modeld as kova_modeld
from openpilot.kovapilot.bridges.auto_engage_runtime import CommaStartUp
from openpilot.kovapilot.engagement.auto_engage import READY_NS
from openpilot.kovapilot.models import small_first as sf
from openpilot.kovapilot.models.output_hold import OutputHold
from openpilot.selfdrive.controls.lib.drive_helpers import should_stop, smooth_value
from openpilot.selfdrive.selfdrived import selfdrived
from openpilot.selfdrive.selfdrived.events import Events

OP = Path(__file__).resolve().parents[2]
MODELD = OP / "selfdrive/modeld/modeld.py"
EventName = log.OnroadEvent.EventName
LaneChangeState = log.LaneChangeState
BIG, SMALL = Path("big_driving_tinygrad.pkl"), Path("driving_tinygrad.pkl")


# ***** the loading of modeld.main(), run as it is with fakes *****

def _loading_source() -> str:
  src = MODELD.read_text(encoding="utf-8")
  start = src.index('  st = time.monotonic()\n  cloudlog.warning("loading model")\n')
  end = src.index("  config_realtime_process(7, 54)\n")
  return "def _block():\n" + src[start:end] + "  return locals()\n"


class Rec(list):
  def add(self, *item):
    self.append(item)


class FakeParams:
  def __init__(self, rec, **values):
    self.rec, self.values = rec, dict(values)

  def put_bool(self, key, value, block=False):
    self.rec.add("put", key, bool(value))
    self.values[key] = bool(value)

  def get_bool(self, key, block=False):
    return bool(self.values.get(key))

  def get(self, key, *args, **kwargs):
    return self.values.get(key)

  def remove(self, key):
    self.values.pop(key, None)


class FakeModel:
  def __init__(self, chestnut):
    self.chestnut = chestnut
    self.vision_input_names = ('img', 'big_img')


class Loads:
  """ModelState stand-in: the big one can raise."""

  def __init__(self, rec, big_fails=False):
    self.rec, self.big_fails = rec, big_fails

  def __call__(self, cam_w, cam_h, chestnut):
    if chestnut and self.big_fails:
      self.rec.add("ModelState", True, "failed")
      raise RuntimeError("no target for AMD")
    self.rec.add("ModelState", chestnut)
    m = FakeModel(chestnut)
    m.warmup = lambda: self.rec.add("warmup", chestnut)
    return m


class FakeModels:
  """kovapilot/addon/modeld.py ModelChoice as modeld calls it (the record in order)."""

  def __init__(self, rec):
    self.rec = rec
    self.big_failure = "load_failed"
    self.provenance = SimpleNamespace(start_hashes=lambda: rec.add("start_hashes"))

  def wait_for_chestnut(self, wait):
    wait()

  def check_big(self, path):
    self.rec.add("check_big", Path(path).name)

  def big_load_error(self):
    return False

  def big_begin(self, path):
    self.rec.add("big_begin", Path(path).name)

  def big_end(self, model, timed_out, path):
    self.rec.add("big_end", model is not None, timed_out)

  def load_small(self, load, path):
    self.rec.add("load_small", Path(path).name)
    return load()

  def running(self, chestnut):
    self.rec.add("running", chestnut)

  def fell_back(self):
    self.rec.add("fell_back")

  def handed_over(self):
    self.rec.add("handed_over")


class Log:
  def __init__(self, rec):
    self.rec = rec

  def warning(self, msg, *a):
    self.rec.add("log", str(msg).split(" in ")[0])

  def error(self, msg, *a):
    self.rec.add("error", str(msg))

  def exception(self, msg, *a):
    self.rec.add("exception", str(msg))


def run_loading(monkeypatch, *, chestnut=True, switch=False, big_fails=False, retry_used=False, gate=None, timeout=60):
  """modeld.main()'s loading part as it is in modeld.py (between 'loading model' and config_realtime_process) with fakes; gate
  holds the big loader at its first step (waiting for the eGPU)."""
  rec = Rec()
  lines = []
  monkeypatch.setattr(sf, "small_model_first_running", lambda params: switch)
  monkeypatch.setattr(sf, "_cloudlog_line", lambda phase, fields: lines.append((phase, fields)))
  params = FakeParams(rec, ChestnutRetry=retry_used)

  def wait_for_chestnut():
    if gate is not None:
      gate.wait()
    rec.add("wait_for_chestnut")
  ns = {"time": __import__("time"), "threading": threading, "cloudlog": Log(rec), "CHESTNUT": chestnut, "params": params,
        "kova_models": FakeModels(rec), "kova_small_first": sf, "LONG_SMOOTH_SECONDS": 0.3, "BIG_MODEL_TIMEOUT": timeout,
        "ModelState": Loads(rec, big_fails), "cam_w": 1928, "cam_h": 1208, "modeld_pkl_path": lambda c: BIG if c else SMALL,
        "wait_for_chestnut": wait_for_chestnut,
        "StateBackup": SimpleNamespace(build=lambda m: rec.add("StateBackup.build", m.chestnut) or object())}
  exec(_loading_source(), ns)
  out = ns["_block"]()
  return out, rec, params, lines


# KOVA: 바탕(0c135111b) modeld.py 불러오기 덩이를 같은 가짜로 돌린 차례(끈 때 이것과 같아야 함)
LOADING_LINE = ("log", "loading model")
STOCK_BIG_OK = [LOADING_LINE, ("big_begin", BIG.name), ("wait_for_chestnut",), ("check_big", BIG.name), ("ModelState", True),
                ("warmup", True),
                ("StateBackup.build", True), ("big_end", True, False), ("put", "ChestnutActive", True), ("load_small", SMALL.name),
                ("ModelState", False), ("running", True), ("put", "ChestnutLoading", False), ("log", "models loaded")]
STOCK_BIG_FAILS_FIRST = [LOADING_LINE, ("big_begin", BIG.name), ("wait_for_chestnut",), ("check_big", BIG.name),
                         ("ModelState", True, "failed"),
                         ("exception", "big model load failed"), ("big_end", False, False),
                         ("error", "big model load failed, cycling onroad to retry"), ("put", "ChestnutRetry", True),
                         ("put", "OnroadCycleRequested", True), ("load_small", SMALL.name), ("ModelState", False), ("running", False),
                         ("put", "ChestnutLoading", False), ("log", "models loaded")]
STOCK_NO_CHESTNUT = [LOADING_LINE, ("load_small", SMALL.name), ("ModelState", False), ("running", False),
                     ("put", "ChestnutLoading", False),
                     ("log", "models loaded")]


def test_1_off_modeld_loads_as_before(monkeypatch):
  out, rec, _, lines = run_loading(monkeypatch, switch=False)
  assert list(rec) == STOCK_BIG_OK
  assert out["model"].chestnut and not out["small_model"].chestnut and not out["small_first"].enabled
  assert lines == []
  out, rec, _, lines = run_loading(monkeypatch, switch=False, big_fails=True)
  assert list(rec) == STOCK_BIG_FAILS_FIRST and out["model"] is out["small_model"] and lines == []
  out, rec, _, lines = run_loading(monkeypatch, switch=False, big_fails=True, retry_used=True)
  assert list(rec) == STOCK_BIG_FAILS_FIRST[:7] + [("put", "ChestnutActive", False)] + STOCK_BIG_FAILS_FIRST[10:]
  # no eGPU: the switch is not even looked at (SmallFirst off), the small model only as before
  out, rec, _, lines = run_loading(monkeypatch, chestnut=False, switch=True)
  assert list(rec) == STOCK_NO_CHESTNUT and not out["small_first"].enabled


def test_1_off_frame_hooks_hand_back_what_they_get():
  first = sf.SmallFirst(False, params=FakeParams(Rec()))
  model = FakeModel(False)
  assert first.begin(None, None, BIG) is False
  assert first.pick(model, None, None, 0.) is model  # nothing read
  action = log.ModelDataV2.Action(desiredCurvature=0.01, desiredAcceleration=0.5)
  assert first.join(action, False, 20., 7, 0.03, 0.) is action and first.join(action, True, 20.) is action
  assert first.params.rec == []


def test_2_on_the_small_model_first_and_the_big_one_behind(monkeypatch):
  gate = threading.Event()
  out, rec, _, lines = run_loading(monkeypatch, switch=True, gate=gate)
  first = out["small_first"]
  # loaded first, runs at once: nothing waited for the big model (its loader is still at the gate)
  assert out["model"] is out["small_model"] and not out["model"].chestnut
  assert list(rec[:4]) == [LOADING_LINE, ("load_small", SMALL.name), ("ModelState", False), ("big_begin", BIG.name)]
  assert ("wait_for_chestnut",) not in rec and ("put", "ChestnutActive", True) not in rec
  assert rec[4:] == [("running", False), ("put", "ChestnutLoading", True), ("log", "models loaded")]
  assert [phase for phase, _ in lines] == ["small_loaded"]
  assert first.enabled and first.state == sf.LOADING and first.result is None
  gate.set()
  first.watcher.join(5)
  assert first.result[0] is not None and first.result[2] is None
  assert rec[-2:] == [("big_end", True, False), ("start_hashes",)]  # recorded and hashed behind, off the realtime thread
  assert ("put", "OnroadCycleRequested", True) not in rec and "ChestnutRetry" not in [r[1] for r in rec if r[0] == "put"]


# ***** the frame loop: pick() before the run, join() right after prev_action = action *****

class Clock:
  def __init__(self, t=100.):
    self.t = t

  def __call__(self):
    return self.t


NOW_NS = 10 ** 12  # the fake logMonoTime clock (CHECK_FRESH_INPUTS)


class FrameSM(dict):
  """modeld's SubMaster as pick() reads it: the messages, valid and logMonoTime (fresh unless told)."""

  def __init__(self, stale=(), invalid=(), **services):
    super().__init__(**services)
    self.valid = defaultdict(lambda: True, dict.fromkeys(invalid, False))
    self.logMonoTime = defaultdict(lambda: NOW_NS - 10_000_000, dict.fromkeys(stale, NOW_NS - 300_000_000))


def _sm(lat=True, long=True, steering=False, standstill=False, stale=(), invalid=()):
  return FrameSM(stale, invalid, carControl=SimpleNamespace(latActive=lat, longActive=long),
                 carState=SimpleNamespace(steeringPressed=steering, standstill=standstill))


DH = SimpleNamespace()  # modeld's DesireHelper: the B rule reads nothing of it


def _ready(clock=None, rec=None):
  """A SmallFirst whose big model just loaded (the watcher's result), the small model running."""
  rec = Rec() if rec is None else rec
  lines = []
  first = sf.SmallFirst(True, params=FakeParams(rec), models=FakeModels(rec), clock=clock or Clock(), clock_ns=lambda: NOW_NS,
                        log_line=lambda phase, fields: lines.append((phase, fields)))
  small, big = FakeModel(False), FakeModel(True)
  first.result = (big, 28.0, None)
  return first, small, big, rec, lines


def _small_frame(first, curvature=0.001, accel=0.1, stop=False):
  """One small model frame through join (its action handed back as it is)."""
  action = log.ModelDataV2.Action(desiredCurvature=curvature, desiredAcceleration=accel, shouldStop=stop)
  assert first.join(action, False, 20.) is action
  return action


STANDING = {"standstill": True}
B_TABLE = [  # janpoo 09:17 B (the parent 09:1x table): (case, sm, vEgo, hand over now or the waits)
  ("engaged, driving", _sm(), 20., ["driving"]),
  ("engaged, full standstill", _sm(**STANDING), 0., "standstill"),
  ("engaged, rolling at 1 km/h", _sm(), 0.28, ["driving"]),
  ("engaged, rolling at 1 km/h with the car's standstill flag", _sm(**STANDING), 0.28, ["driving"]),  # carrot (b): under 0.01 m/s
  ("steering only (always-on), full standstill", _sm(long=False, **STANDING), 0., "standstill"),
  ("not engaged, driving", _sm(lat=False, long=False), 20., "not_engaged"),
  ("not engaged, standing", _sm(lat=False, long=False, **STANDING), 0., "not_engaged"),
  ("the driver steers, full standstill", _sm(steering=True, **STANDING), 0., ["steering"]),
  ("the driver steers, not engaged", _sm(lat=False, long=False, steering=True), 20., ["steering"]),
  ("stale carState, not engaged", _sm(lat=False, long=False, stale=("carState",)), 20., ["stale_carState"]),
  ("invalid carControl, full standstill", _sm(invalid=("carControl",), **STANDING), 0., ["stale_carControl"]),
]


@pytest.mark.parametrize("case,sm,v,expect", B_TABLE, ids=[c[0] for c in B_TABLE])
def test_3_b_hand_over_only_standing_or_not_engaged(case, sm, v, expect):
  first, small, big, rec, lines = _ready()
  _small_frame(first)
  chestnut = SimpleNamespace(big=False, sends=37)
  got = first.pick(small, sm, DH, v, chestnut)
  if isinstance(expect, str):
    assert got is big and first.state == sf.BIG and first.handover["reason"] == expect
    assert ("put", "ChestnutActive", True) in rec and ("handed_over",) in rec
    assert chestnut.big is True and chestnut.sends == 0  # the eGPU metrics at its next send, as a stock start
    assert ("put", "ChestnutLoading", False) not in rec  # only after the screen has seen the big model
  else:
    for _ in range(100):  # 5 s more: no limit
      assert first.pick(small, sm, DH, v, chestnut) is small
    assert first.state == sf.READY and ("put", "ChestnutActive", True) not in rec and not chestnut.big
    assert [phase for phase, _ in lines] == ["big_loaded", "deferred"] and lines[1][1]["waits"] == expect


def test_3_strict_standstill_constant(monkeypatch):
  # carrot (b) STRICT_STANDSTILL: carState.standstill and under 0.01 m/s; off: under 0.3 m/s (modeld's curvature hold)
  assert sf.standstill(0.005, True) and not sf.standstill(0.005, False) and not sf.standstill(0.2, True)
  monkeypatch.setattr(sf, "STRICT_STANDSTILL", False)
  assert sf.standstill(0.2, False) and not sf.standstill(0.3, True)
  first, small, big, _, _ = _ready()
  _small_frame(first)
  assert first.pick(small, _sm(), DH, 0.2) is big and first.handover["reason"] == "standstill"


def test_3_fresh_inputs_constant(monkeypatch):
  # carrot (a) CHECK_FRESH_INPUTS off: the hand-over does not look at the inputs' age
  monkeypatch.setattr(sf, "CHECK_FRESH_INPUTS", False)
  first, small, big, _, _ = _ready()
  assert first.pick(small, _sm(lat=False, long=False, stale=sf.FRESH_INPUTS), DH, 20.) is big


def test_3_waiting_lines_on_a_change_and_once_a_minute():
  clock = Clock()
  first, small, big, _, lines = _ready(clock)
  _small_frame(first)
  for i in range(20 * 150):  # 150 s engaged on a highway, the driver steering from 70 s to 72 s, then standing at 149.5 s
    clock.t = 100. + i * DT_MDL
    steering = 70. <= i * DT_MDL < 72.
    standing = i * DT_MDL >= 149.5
    got = first.pick(small, _sm(steering=steering, standstill=standing), DH, 0. if standing else 30.)
    if got is big:
      break
  waits = [(fields["waits"], fields["waited_s"]) for phase, fields in lines if phase == "deferred"]
  assert waits == [(["driving"], 0.), (["driving"], 60.), (["steering"], 70.), (["driving"], 72.), (["driving"], 132.)]
  assert got is big and first.handover["waited_s"] == 149.5  # the wait goes into the hand-over line


# ***** 4 the join: curvature, acceleration and shouldStop *****

def _hand_over(first, small, big, sm=None, v=0.):
  assert first.pick(small, sm or _sm(lat=False, long=False), DH, v) is big


def test_4_the_curvature_goes_on_from_the_small_model_and_reaches_the_big_model_in_2_s():
  clock = Clock()
  first, small, big, rec, lines = _ready(clock)
  # the small model curving slowly (its own frame to frame change 1e-5), not engaged and moving (B hands over at once)
  sent = [float(_small_frame(first, curvature=0.0010 + i * 1e-5).desiredCurvature) for i in range(20)]
  _hand_over(first, small, big, v=25.)
  big_curvature = [0.0030 + i * 1e-5 for i in range(60)]  # the big model sees 2e-3 more (1.25 m/s^2 at 25 m/s)
  actions = [log.ModelDataV2.Action(desiredCurvature=k, desiredAcceleration=0.1, shouldStop=False) for k in big_curvature]
  big32 = [float(a.desiredCurvature) for a in actions]  # as modeld's float32 field holds it
  outs = []
  for a in actions:
    clock.t += 0.05
    outs.append(first.join(a, True, 25.))
  sent += [float(o.desiredCurvature) for o in outs]
  delta = sent[19] - big32[0]
  assert sent[20] == pytest.approx(sent[19], abs=1e-9)  # the hand-over frame goes on from the small model's frame before
  steps = [b - a for a, b in itertools.pairwise(sent[19:])]
  assert max(abs(s) for s in steps) <= 1e-5 + abs(delta) / 40 + 1e-9  # one small model step + delta/40 at most
  for n in range(40):  # delta going down to 0 on a straight line
    assert sent[20 + n] - big32[n] == pytest.approx(delta * (1 - n / 40), abs=1e-9)
  assert all(o is a for o, a in zip(outs[40:], actions[40:], strict=True))  # then the big model's own action as it is
  handover = next(fields for phase, fields in lines if phase == "handover")
  assert handover["dk"] == pytest.approx(delta, rel=1e-5) and handover["dlat"] == pytest.approx(delta * 25 ** 2, rel=1e-5)
  assert ("put", "ChestnutLoading", False) in rec and first.state == sf.DONE
  assert "joined" in [phase for phase, _ in lines]


def _stock_chain(raws, prev):
  """modeld's acceleration as get_action_from_model gives it: smooth_value of the model's target, LONG_SMOOTH_SECONDS 0.3."""
  out = []
  for r in raws:
    prev = float(smooth_value(r, prev, 0.3))
    out.append(prev)
  return out


@pytest.mark.parametrize("a_small,r_big", [(-0.55, 0.8), (0.0, -2.0), (0.3, 0.3)])  # starts to go / brakes hard / the same
def test_4_the_acceleration_and_should_stop_are_joined_too(a_small, r_big):
  # janpoo B: standing engaged, the small model held still (a_small), the big model's target r_big from its first frame
  first, small, big, _, _ = _ready()
  _small_frame(first, curvature=0.0, accel=a_small, stop=a_small < 0.1)
  _hand_over(first, small, big, sm=_sm(**STANDING), v=0.)
  stock = _stock_chain([r_big] * 100, a_small)
  actions = [log.ModelDataV2.Action(desiredCurvature=0., desiredAcceleration=a, shouldStop=should_stop(0., r_big)) for a in stock]
  outs = [first.join(action, True, 0.) for action in actions]
  sent = [float(o.desiredAcceleration) for o in outs]
  # what it should be: the same 0.3 s smoothing of a target going from the small model's last value to the big model's in 2 s
  target = [r_big + (a_small - r_big) * max(0., 1 - n / 40) for n in range(100)]
  want = _stock_chain(target, a_small)
  done = next(i for i, (o, action) in enumerate(zip(outs, actions, strict=True)) if o is action)  # the model's own from here
  assert sent[:done] == pytest.approx(want[:done], abs=1e-5)
  assert all(abs(s - w) < sf.JOIN_ACCEL_DONE for s, w in zip(sent[done:], want[done:], strict=True))
  assert all(o is action for o, action in zip(outs[done:], actions[done:], strict=True))
  assert sent[0] == pytest.approx(a_small, abs=1e-5)  # no step at the hand-over frame
  jerk_join = max(abs(b - a) for a, b in itertools.pairwise([a_small, *sent])) / DT_MDL
  jerk_stock = max(abs(b - a) for a, b in itertools.pairwise([a_small, *stock])) / DT_MDL
  if a_small != r_big:
    assert jerk_join < 0.2 * jerk_stock  # 2 s instead of the 0.3 s smoothing alone
    assert 40 < done < 100  # the acceleration part ends after the 2 s, once under JOIN_ACCEL_DONE
  stops = [o.shouldStop for o in outs]
  assert stops == [should_stop(0., t) for t in target]
  if a_small < 0.1 <= r_big:  # starting: shouldStop holds until the joined target passes 0.1 m/s^2, not at the first frame
    first_go = stops.index(False)
    assert 10 < first_go < 40 and all(stops[:first_go])


def test_4_join_accel_off_and_join_seconds_0(monkeypatch):
  monkeypatch.setattr(sf, "JOIN_ACCEL", False)
  first, small, big, _, _ = _ready()
  _small_frame(first, accel=-0.6, stop=True)
  _hand_over(first, small, big)
  action = log.ModelDataV2.Action(desiredCurvature=0.001, desiredAcceleration=0.5, shouldStop=False)
  out = first.join(action, True, 0.)
  assert float(out.desiredAcceleration) == pytest.approx(0.5) and out.shouldStop is False  # the curvature only
  monkeypatch.setattr(sf, "JOIN_SECONDS", 0.)
  first, small, big, _, _ = _ready()
  _small_frame(first, curvature=0.001)
  _hand_over(first, small, big)
  action = log.ModelDataV2.Action(desiredCurvature=0.003)
  assert first.join(action, True, 25.) is action


def test_4_at_a_standstill_the_held_curvature_and_a_stock_start():
  # modeld holds the curvature under 0.3 m/s (prev_action, both models): the hand-over at a standstill has nothing to join and the
  # start is a stock start (from the held value to the model's own as the car passes 0.3 m/s)
  first, small, big, _, lines = _ready()
  held = 0.0123
  _small_frame(first, curvature=held, accel=-0.5, stop=True)
  _hand_over(first, small, big, sm=_sm(**STANDING), v=0.)
  outs = []
  for n in range(30):  # 1 s standing (held), then starting: the big model's own curvature from 0.3 m/s
    k = held if n < 20 else 0.002
    outs.append(first.join(log.ModelDataV2.Action(desiredCurvature=k, desiredAcceleration=-0.5, shouldStop=True), True, 0.))
  handover = next(fields for phase, fields in lines if phase == "handover")
  assert handover["dk"] == pytest.approx(0., abs=1e-9)
  assert [float(o.desiredCurvature) for o in outs] == pytest.approx([held] * 20 + [0.002] * 10, abs=1e-9)


class FakeLCN:
  model_key = "local:x"

  def __init__(self, centering):
    self.centering = centering

  def set_model_key(self, key):
    self.model_key = key

  def update_modeld(self, *args):
    return self.centering

  def publish(self, meta):
    pass


class FakeALC:
  def __init__(self, ret=None):
    self.ret = ret

  def assist_curvature(self, *args):
    return 0.

  def return_curvature(self, *args):
    return self.ret

  def settle_curvature(self, *args):
    return None


def test_4_our_additions_go_on_top_of_the_join_and_the_return_still_overwrites():
  # modeld: the join right after prev_action = action, before fill_model_msg and our LaneCurvature (unchanged)
  src = MODELD.read_text(encoding="utf-8")
  a = src.index("      prev_action = action\n")
  b = src.index("      action = small_first.join(action, model.chestnut, v_ego, meta_main.frame_id, model_execution_time, frame_drop_ratio)")
  c = src.index("      fill_model_msg(modelv2_send, model_output, action,")
  d = src.index("      prev_action = kova_curvature.update(")
  assert a < b < c < d and src.count("small_first.join(") == 1
  first, small, big, _, _ = _ready()
  choice = SimpleNamespace(big_sha=None, provenance=SimpleNamespace(record=dict))
  lcn = FakeLCN(0.0002)

  def frame(curvature, chestnut, alc):
    model_action = log.ModelDataV2.Action(desiredCurvature=curvature, desiredAcceleration=0.2)
    action = first.join(model_action, chestnut, 20.)
    msg = messaging.new_message('modelV2')
    msg.modelV2.action = action  # fill_model_msg
    prev = kova_modeld.LaneCurvature().update({}, msg, None, SimpleNamespace(lane_change_state=LaneChangeState.off), alc, lcn,
                                              None, 20., action, model_action, chestnut, choice)
    return float(msg.modelV2.action.desiredCurvature), prev, model_action, action

  sent_small, _, _, _ = frame(0.001, False, FakeALC())
  assert sent_small == pytest.approx(0.0012, abs=1e-9)  # our lane centering on top as now
  _hand_over(first, small, big, v=20.)
  sent_big, prev, model_action, action = frame(0.003, True, FakeALC())
  assert float(action.desiredCurvature) == pytest.approx(0.001, abs=1e-9)  # the big model's curvature joined from the small one's
  assert sent_big == pytest.approx(0.0012, abs=1e-9)  # and the centering on top of it
  assert prev is model_action  # modeld's prev_action keeps the model's own
  sent_ret, prev, _, _ = frame(0.003, True, FakeALC(ret=-0.004))  # the lane change return overwrites as before
  assert sent_ret == pytest.approx(-0.004, abs=1e-9) and float(prev.desiredCurvature) == pytest.approx(-0.004, abs=1e-9)


def _loading_frames(first, clock, count=41):
  for i in range(count):
    clock.t = 100. + i * 0.05 + (0.07 if i >= 35 else 0.)  # one 0.12 s gap between two modelV2
    fid = i + (3 if i >= 25 else 0)  # three camera frames dropped
    first.join(log.ModelDataV2.Action(desiredCurvature=0.001), False, 20., fid, 0.031 if i != 30 else 0.062, 0.004)


def test_loading_summary_once_a_second_with_the_late_frames():
  # carrot (c) COUNT_LATE: one frame's work over 50 ms, a gap between two modelV2 over 100 ms, dropped camera frames - counted only
  clock = Clock()
  first, _, _, _, lines = _ready(clock)
  first.result = None  # still loading
  _loading_frames(first, clock)
  summaries = [fields for phase, fields in lines if phase == "loading"]
  assert len(summaries) == 2 and summaries[0]["frames"] == 21 and summaries[0]["drop_perc"] == 0.4
  assert (summaries[0]["late_work"], summaries[0]["late_gap"], summaries[0]["late_camera"]) == (0, 0, 0)
  assert summaries[1]["frames"] == 20 and summaries[1]["exec_ms_max"] == 62.0 and summaries[1]["gap_ms_max"] == 120.0
  assert (summaries[1]["late_work"], summaries[1]["late_gap"], summaries[1]["late_camera"]) == (1, 1, 3)
  assert first.state == sf.LOADING  # nothing done with them (D4)


def test_loading_summary_without_the_late_counts(monkeypatch):
  monkeypatch.setattr(sf, "COUNT_LATE", False)
  clock = Clock()
  first, _, _, _, lines = _ready(clock)
  first.result = None
  _loading_frames(first, clock)
  summaries = [fields for phase, fields in lines if phase == "loading"]
  assert len(summaries) == 2 and not {"late_work", "late_gap", "late_camera"} & set(summaries[1])
  assert summaries[1]["exec_ms_max"] == 62.0


# ***** carrot (d): the big model run on zeros before it takes over *****

class Timer:
  """perf_counter stand-in: each warmup takes the next of the given seconds."""

  def __init__(self, seconds):
    self.seconds, self.t, self.calls = list(seconds), 0., 0

  def __call__(self):
    self.calls += 1
    if self.calls % 2 == 0:  # the call after a warmup
      self.t += self.seconds.pop(0)
    return self.t


def _watched(seconds, fails_at=None):
  rec = Rec()
  lines = []
  first = sf.SmallFirst(True, params=FakeParams(rec), models=FakeModels(rec), timer=Timer(seconds),
                        log_line=lambda phase, fields: lines.append((phase, fields)))
  big = FakeModel(True)
  runs = []

  def warmup():
    runs.append(len(runs))
    if fails_at is not None and len(runs) == fails_at:
      raise RuntimeError("chestnut failed with 3")
  big.warmup = warmup
  loader = threading.Thread(target=lambda: None)
  loader.start()
  first.t_big = first.clock()
  first._watch(loader, lambda: big, BIG)
  return first, big, runs, rec, lines


def test_d_pre_run_ok_then_it_takes_over():
  first, big, runs, rec, lines = _watched([0.300, 0.080, 0.045, 0.048, 0.049])  # the first two slow (its first runs)
  assert len(runs) == 5 and first.result[0] is big and first.result[2] is None
  pre = next(fields for phase, fields in lines if phase == "pre_run")
  assert pre["ok"] and pre["ms"] == [300.0, 80.0, 45.0, 48.0, 49.0]
  assert rec[-2:] == [("big_end", True, False), ("start_hashes",)]  # run before it is recorded and hashed


@pytest.mark.parametrize("seconds,fails_at,reason", [
  ([0.040, 0.040, 0.040, 0.051, 0.040], None, "pre_run_slow"),
  ([0.040, 0.040], 3, "pre_run_failed"),
])
def test_d_pre_run_slow_or_failed_keeps_the_small_model(seconds, fails_at, reason):
  first, _, _, rec, lines = _watched(seconds, fails_at)
  assert first.result[0] is None and first.result[2] == reason
  assert ("big_end", True, False) in rec  # the load itself was fine: recorded as loaded
  small = FakeModel(False)
  assert first.pick(small, _sm(lat=False, long=False), DH, 0.) is small and first.state == sf.DONE
  assert [r for r in rec if r[0] == "put"] == [("put", "ChestnutLoading", False)]  # no ChestnutActive: no bigModelFailed
  assert [phase for phase, _ in lines] == ["pre_run", "big_failed"] and lines[-1][1]["reason"] == reason


def test_d_pre_run_off(monkeypatch):
  monkeypatch.setattr(sf, "PRE_RUN", False)
  first, big, runs, _, lines = _watched([])
  assert runs == [] and first.result[0] is big and lines == []


# ***** 5 a big model failure or time-out *****

def test_5_a_big_model_failure_leaves_the_small_model_and_no_big_model_failed(monkeypatch):
  out, rec, _, lines = run_loading(monkeypatch, switch=True, big_fails=True)
  first = out["small_first"]
  first.watcher.join(5)
  assert first.result == (None, first.result[1], "load_failed")
  small = out["model"]
  assert first.pick(small, _sm(lat=False, long=False), DH, 25.) is small and first.state == sf.DONE
  puts = [r for r in rec if r[0] == "put"]
  assert puts == [("put", "ChestnutLoading", True), ("put", "ChestnutLoading", False)]  # ChestnutActive never: no bigModelFailed
  assert ("big_end", False, False) in rec and ("put", "OnroadCycleRequested", True) not in rec
  assert [phase for phase, _ in lines] == ["small_loaded", "big_failed"]
  action = log.ModelDataV2.Action(desiredCurvature=0.004)
  assert first.pick(small, _sm(lat=False, long=False), DH, 25.) is small and first.join(action, False, 25.) is action


def test_5_a_big_model_over_the_time_limit(monkeypatch):
  gate = threading.Event()
  out, rec, _, lines = run_loading(monkeypatch, switch=True, gate=gate, timeout=0.2)
  first = out["small_first"]
  first.watcher.join(5)
  assert first.result[0] is None and first.result[2] == "load_timeout" and ("big_end", False, True) in rec
  small = out["model"]
  assert first.pick(small, _sm(lat=False, long=False), DH, 0.) is small and first.state == sf.DONE
  gate.set()  # it comes late: not taken (as the stock join's time-out)
  assert first.pick(small, _sm(lat=False, long=False), DH, 0.) is small
  assert "ChestnutActive" not in [r[1] for r in rec if r[0] == "put"]
  assert lines[-1][0] == "big_failed" and lines[-1][1]["reason"] == "load_timeout"


# ***** 6 a big model error after the hand-over: the stock way back *****

def test_6_after_the_hand_over_a_big_model_error_takes_the_stock_way_back():
  first, small, big, rec, lines = _ready()
  _small_frame(first)
  _hand_over(first, small, big, sm=_sm(**STANDING))
  first.join(log.ModelDataV2.Action(desiredCurvature=0.003), True, 0.)
  # its first NaN frame: no good big model frame before, so OutputHold does not hold it - modeld's stock except takes the small model
  big.kova_hold_backup = object()

  def nan_run(*args):
    big.kova_nonfinite = [float("nan")]
    raise RuntimeError("model output not finite")
  big.run = nan_run
  with pytest.raises(RuntimeError):
    OutputHold(clock=lambda: 0., log=lambda line: None).run(big, {}, {}, {})
  # the stock lines put ChestnutActive False and take the small model; the next pick sees it
  assert first.pick(small, _sm(**STANDING), DH, 0.) is small and first.state == sf.DONE
  assert ("put", "ChestnutLoading", False) in rec and [p for p, _ in lines][-1] == "fell_back"
  small_action = log.ModelDataV2.Action(desiredCurvature=0.001)
  assert first.join(small_action, False, 0.) is small_action


def test_6_modeld_fallback_lines_are_the_stock_ones():
  src = MODELD.read_text(encoding="utf-8")
  fallback = src[src.index('      cloudlog.exception("big model failed, fall back to small")'):src.index("    mt2 = time.perf_counter()")]
  assert 'params.put_bool("ChestnutActive", False)' in fallback and "model = small_model" in fallback
  assert "small_first" not in fallback


# ***** 7 selfdrived *****

class AnySM(dict):
  """SubMaster stand-in for the whole update_events: every service a default message, alive, valid and on time."""

  def __init__(self, **services):
    super().__init__(**services)
    self.seen = defaultdict(lambda: True)
    self.alive = defaultdict(lambda: True)
    self.valid = defaultdict(lambda: True)
    self.freq_ok = defaultdict(lambda: True)
    self.updated = defaultdict(lambda: False)
    self.recv_frame = defaultdict(lambda: 1000)
    self.logMonoTime = defaultdict(int)
    self.frame = 1000

  def __missing__(self, key):
    value = getattr(messaging.new_message(key).as_reader(), key)
    self[key] = value
    return value

  def _all(self, table, services):
    return all(table[s] for s in (services if services is not None else list(self)))

  def all_checks(self, services=None):
    return self._all(self.alive, services) and self._all(self.valid, services) and self._all(self.freq_ok, services)

  def all_alive(self, services=None):
    return self._all(self.alive, services)

  def all_freq_ok(self, services=None):
    return self._all(self.freq_ok, services)


def _model_v2(big=False, drop=0.):
  msg = messaging.new_message('modelV2')
  msg.modelV2.big = big
  msg.modelV2.frameDropPerc = drop
  return msg.as_reader().modelV2


def selfdrived_on(monkeypatch, *, on, loading=True, model_v2=None):
  sd = object.__new__(selfdrived.SelfdriveD)
  sd.CP = car.CarParams.new_message(brand="hyundai", safetyConfigs=[{"safetyModel": "hyundaiCanfd"}]).as_reader()
  device = messaging.new_message('deviceState')
  device.deviceState.freeSpacePercent = 100
  calibration = messaging.new_message('extrinsicsCalibration')
  calibration.extrinsicsCalibration.calStatus = log.ExtrinsicsCalibration.Status.calibrated
  motion = messaging.new_message('deviceMotion')
  motion.deviceMotion.posenetOK = motion.deviceMotion.inputsOK = True
  sd.sm = AnySM(modelV2=model_v2 if model_v2 is not None else _model_v2(), deviceState=device.as_reader().deviceState,
                extrinsicsCalibration=calibration.as_reader().extrinsicsCalibration, deviceMotion=motion.as_reader().deviceMotion,
                pandaStates=[])
  sd.sm.recv_frame["lateralManeuverPlan"] = sd.sm.recv_frame["alertDebug"] = 0
  sd.params = FakeParams(Rec())
  sd.events = Events()
  sd.enabled = False
  sd.initialized = True
  sd.startup_event = None
  sd.big_model_loading = sd.big_model_active = sd.big_model_failed = False
  sd.big_model_ready_t = 0.
  sd.chestnut_loading, sd.chestnut_active = loading, None
  sd.small_first_on, sd.small_first_running = on, False
  sd.dashcam_hold = None
  sd.always_lateral = None
  sd.dm_lockout_set = False
  sd.car_events = SimpleNamespace(update=lambda *args: SimpleNamespace(to_msg=list))
  sd.CS_prev = car.CarState.new_message()
  sd.startup_cruise_checked = True
  sd.is_ldw_enabled = False
  sd.calibrated_pose = None
  sd.excessive_actuation = False
  sd.mismatch_counter = sd.cruise_mismatch_counter = sd.last_steering_pressed_frame = 0
  sd.panda_disallowed_steps = sd.steer_yield_frames = 0
  sd.not_running_prev = None
  sd.logged_comm_issue = None
  sd.rk = SimpleNamespace(lagging=False)
  sd.camera_packets = ["narrowRoadCameraState", "cabinCameraState", "wideRoadCameraState"]
  sd.sensor_packets = ["accelerometer", "gyroscope"]
  sd.gps_location_service = "gpsLocation"
  sd.distance_traveled = 0
  sd.clock = 1000.
  monkeypatch.setattr(selfdrived.time, "monotonic", lambda: sd.clock)
  return sd


def _cs():
  return car.CarState.new_message(canValid=True, vEgo=20.).as_reader()


def step(sd, seconds, every=0.01):
  for _ in range(int(round(seconds / every))):
    sd.clock += every
    sd.update_events(_cs())


def test_7_on_the_small_model_does_not_wait_and_model_lagging_stays(monkeypatch):
  sd = selfdrived_on(monkeypatch, on=True, model_v2=_model_v2(big=False, drop=2.0))
  sd.sm.alive["modelV2"] = False  # modeld still loading the small model: loading as now
  sd.update_events(_cs())
  assert EventName.bigModelLoading in sd.events.names and not sd.small_first_running
  sd.sm.alive["modelV2"] = True  # the small model sends
  sd.clock += 0.01
  sd.update_events(_cs())
  assert EventName.bigModelLoading not in sd.events.names and sd.small_first_running  # no entry block from the big model load
  assert EventName.modeldLagging not in sd.events.names  # the stock 5 s after a load
  step(sd, 4.9)
  assert EventName.modeldLagging not in sd.events.names
  step(sd, 0.2)
  assert EventName.modeldLagging in sd.events.names  # while the big model still loads (ChestnutLoading set)
  assert EventName.bigModelFailed not in sd.events.names
  # a lost modelV2 while the small model drives is a comm issue (not held back as a load)
  sd.sm.alive["modelV2"] = False
  sd.update_events(_cs())
  assert EventName.commIssue in sd.events.names and EventName.bigModelLoading not in sd.events.names
  # the hand-over (ChestnutActive True, ChestnutLoading off 1 s later): no new settling, nothing new
  sd.sm.alive["modelV2"] = True
  sd.sm["modelV2"] = _model_v2(big=True, drop=2.0)
  sd.chestnut_active = True
  step(sd, 1.0)
  sd.chestnut_loading = False
  sd.update_events(_cs())
  assert EventName.modeldLagging in sd.events.names and EventName.bigModelFailed not in sd.events.names


def test_7_off_as_before(monkeypatch):
  sd = selfdrived_on(monkeypatch, on=False, model_v2=_model_v2(big=False, drop=2.0))
  step(sd, 6.0)
  assert EventName.bigModelLoading in sd.events.names and EventName.modeldLagging not in sd.events.names  # held back while loading
  assert not sd.small_first_running
  sd.chestnut_loading = False
  sd.update_events(_cs())
  assert EventName.bigModelLoading not in sd.events.names and EventName.modeldLagging not in sd.events.names  # 5 s after the load
  step(sd, 5.1)
  assert EventName.modeldLagging in sd.events.names


def test_7_on_before_the_small_model_runs_it_is_loading_as_now(monkeypatch):
  sd = selfdrived_on(monkeypatch, on=True)
  sd.sm.alive["modelV2"] = False  # modeld still loading the small model
  sd.update_events(_cs())
  assert EventName.bigModelLoading in sd.events.names and not sd.small_first_running
  sd.sm.alive["modelV2"] = True
  sd.sm["modelV2"] = _model_v2(big=True)  # a big model modelV2 (the switch off in modeld): not the small model first
  sd.update_events(_cs())
  assert EventName.bigModelLoading in sd.events.names and not sd.small_first_running


def test_7_getting_ready_is_released_by_the_small_model():
  # CommaStartUp (Getting Ready) looks at modelV2 and longitudinalPlan being fresh, not at which model sends them
  cp = car.CarParams.new_message(safetyConfigs=[{"safetyModel": "hyundaiCanfd"}]).as_reader()
  startup = CommaStartUp(cp)
  panda = messaging.new_message('pandaStates', 1)
  panda.pandaStates[0].safetyModel = "hyundaiCanfd"
  now = 10 ** 10
  sm = AnySM(modelV2=_model_v2(big=False), pandaStates=panda.as_reader().pandaStates)
  sm.logMonoTime = defaultdict(lambda: now)
  cs = car.CarState.new_message(canValid=True).as_reader()
  startup.update(cs, sm, initialized=True, enabled=False, now_ns=now)
  assert startup.preparing
  sm.logMonoTime = defaultdict(lambda: now + READY_NS)  # still sending
  startup.update(cs, sm, initialized=True, enabled=False, now_ns=now + READY_NS)
  assert not startup.preparing


def test_7_the_stock_selfdrived_line():
  src = (OP / "selfdrive/selfdrived/selfdrived.py").read_text(encoding="utf-8")
  assert "loading = self._kova_small_first_loading(self.chestnut_loading)" in src
  assert src.count("_kova_small_first_loading") == 1


def test_the_rule_is_b_only():
  # janpoo 09:17 'B 로만': no while-driving path or A/B switch left in the rule
  src = (OP / "kovapilot/models/small_first.py").read_text(encoding="utf-8")
  for gone in ("HANDOVER_WHILE_DRIVING", "CURVE_LAT_ACCEL", "DrivingFacts", "lane_change_off"):
    assert gone not in src, gone
  assert math.isclose(sf.JOIN_SECONDS, 2.0) and sf.join_frames() == 40
