"""KOVA kova_sorentolongimpl_1207 (janpoo 2026-12-07 12:59:21, 14:04:50 '1. A 2. A 3. A', 15:11:13 '나').

(1) The radar rewiring check (vehicle/radar_scc_check.py): only after panda took the car safety mode, the first 10 s, frames
    received on bus 0 / bus 2 (not panda's copies 128 / 130) of SCC11, SCC12, FCA11; over the last 2 s, decided more than 2 s
    after the start: bus 2 only (with FCA11) = moved, bus 0 only = stock, anything else = the kept result stays. Kept once
    per change; only the cars of decision 1 A count at all.
(2) card passes the kept result to get_car (kova_radar_scc_moved) and runs the check only on those cars.
(3) Link display (decision 4 A): a Hyundai/Kia CAN car with openpilot longitudinal shows the automatic cruise unsupported and
    selfdrived requests nothing (its panda never allows on the pedals: the same as before on the car); CAN FD, the stock
    automatic cruise and other brands as before.
KOVA: (1) 개조 확인 판단 표·저장 한 번·범위 밖 셈 0 (2) card → get_car 인자 (3) CAN 콤마 종방향 차 자동 크루즈 '지원 안 함', CAN-FD 그대로.
"""
import gc
import itertools
from pathlib import Path
from types import SimpleNamespace

import pytest
from opendbc.car import gen_empty_fingerprint
from opendbc.car.hyundai.interface import CarInterface
from opendbc.car.hyundai.tests.test_canfd_angle_capability import angle_fingerprint
from opendbc.car.hyundai.values import CAR, HyundaiFlags
from opendbc.safety import ALTERNATIVE_EXPERIENCE

from openpilot.cereal import messaging
from openpilot.kovapilot.addon import card as kova_card  # kova_up10_1215 3부: card's KOVA part moved there
from openpilot.common.params import Params
from openpilot.common.prefix import OpenpilotPrefix
from openpilot.kovapilot.bridges.auto_engage_runtime import AutoEngageRuntime
from openpilot.kovapilot.config import kova_params_cache
from openpilot.kovapilot.config.setting_conditions import (auto_cruise_capable, car_facts, condition_states,
                                                           openpilot_auto_engage_capable)
from openpilot.kovapilot.vehicle import radar_scc_check as R
from openpilot.kovapilot.vehicle.stock_auto_cruise import apply_stock_auto_cruise
from openpilot.selfdrive.car import card

SCC11, SCC12, FCA11 = 0x420, 0x421, 0x38D
CAR_MODE = [SimpleNamespace(safetyModel="hyundai")]
ELM327 = [SimpleNamespace(safetyModel="elm327")]
CAN_MSGS = (0x260, 0x386, 0x394, 0x420, 0x421, 0x4F1, 0x50A, 0x58B, 0x251, 0x340)


def can_fingerprint(fca=True):
  fp = gen_empty_fingerprint()
  for addr in CAN_MSGS:
    fp[0][addr] = 8
  fp[2][0x340] = 8
  fp[2][0x485] = 4
  if fca:
    fp[2][0x38D] = 8
  return fp


def cp_of(platform=CAR.KIA_SORENTO, fp=None, alpha_long=False, moved=False):
  return CarInterface.get_params(str(platform), fp if fp is not None else can_fingerprint(), [], alpha_long, False, False,
                                 kova_radar_scc_moved=moved)


class FakeParams:
  def __init__(self, saved=None, raises=False):
    self.values = {} if saved is None else {R.PARAM: saved}
    self.puts = []
    self.raises = raises

  def get(self, key, **kwargs):
    if self.raises:
      raise RuntimeError("unknown key")
    return self.values.get(key)

  def put(self, key, value, **kwargs):
    self.puts.append((key, value))
    self.values[key] = value


def packets(start_s, end_s, sources):
  """10 ms CAN packets [(nanos, [(addr, dat, src)])]; sources: {(addr, src): hz}"""
  out = []
  for i in range(int(round(start_s * 100)), int(round(end_s * 100))):
    frames = [(addr, b"\x00" * 8, src) for (addr, src), hz in sources.items() if hz and i % int(round(100 / hz)) == 0]
    frames.append((0x260, b"\x00" * 8, 0))  # some other traffic
    out.append((i * 10_000_000, frames))
  return out


def run(check, pkts, pandas=CAR_MODE):
  """card steps one packet each; the step the check finished (or None)"""
  for t, frames in pkts:
    if check.update([(t, frames)], pandas(t) if callable(pandas) else pandas):
      return t
  return None


MOVED = {(SCC11, 2): 50, (SCC12, 2): 50, (FCA11, 2): 50, (SCC11, 128): 50, (SCC12, 128): 50, (FCA11, 128): 50}
STOCK = {(SCC11, 0): 50, (SCC12, 0): 50, (FCA11, 0): 50, (SCC11, 130): 50, (SCC12, 130): 50, (FCA11, 130): 50}
JOINED = {(a, b): 50 for a in (SCC11, SCC12, FCA11) for b in (0, 2)}  # the 8ed5 12/05 logs: the buses joined
NO_FCA = {(SCC11, 2): 50, (SCC12, 2): 50}
COPIES = {(SCC11, 128): 50, (SCC12, 128): 50, (FCA11, 128): 50, (SCC11, 130): 50, (SCC12, 130): 50}


@pytest.mark.parametrize("sources,result", [
  (MOVED, "moved"), (STOCK, "stock"), (JOINED, "unchanged"), (NO_FCA, "unchanged"), ({}, "unchanged"), (COPIES, "unchanged"),
])
def test_judgement_table(sources, result):
  params = FakeParams()
  check = R.RadarSccCheck(cp_of(), params)
  t = run(check, packets(0.0, 12.0, sources))
  assert check.result == result
  if result == "unchanged":
    assert t == R.WINDOW_NS and params.puts == []
  else:
    # decided as soon as more than 2 s are counted, never before
    assert R.SPAN_NS < t <= R.SPAN_NS + 20_000_000
    assert len(params.puts) == 1
    key, record = params.puts[0]
    assert key == R.PARAM and record["version"] == R.VERSION and record["car"] == "KIA_SORENTO"
    assert record["moved"] == (result == "moved")
    bus = 1 if result == "moved" else 0
    assert record["hz"]["scc12"][bus] == pytest.approx(50.0, abs=1.0) and record["hz"]["scc12"][1 - bus] == 0.0
    assert R.read_radar_scc_moved(params) == (result == "moved")


def test_not_two_seconds_and_outside_ten_seconds_keep_it():
  # the radar on bus 2 for 1.5 s only, then nothing
  check = R.RadarSccCheck(cp_of(), FakeParams())
  pkts = packets(0.0, 1.5, MOVED) + packets(1.5, 12.0, {})
  assert run(check, pkts) == R.WINDOW_NS and check.result == "unchanged"
  # the radar only after the 10 s
  check = R.RadarSccCheck(cp_of(), FakeParams())
  pkts = packets(0.0, 10.5, {}) + packets(10.5, 14.0, MOVED)
  assert run(check, pkts) == R.WINDOW_NS and check.result == "unchanged"


def test_counts_only_after_panda_took_the_car_safety_mode():
  # fingerprinting (elm327, buses joined) for 5 s, then the car mode with the radar on bus 2
  check = R.RadarSccCheck(cp_of(), FakeParams())
  pkts = packets(0.0, 5.0, JOINED) + packets(5.0, 15.0, MOVED)
  t = run(check, pkts, lambda t: ELM327 if t < 5_000_000_000 else CAR_MODE)
  assert check.result == "moved" and check.start_ns == 5_000_000_000
  assert 7_000_000_000 < t <= 7_020_000_000
  # never in the car mode: never counts, and gives up after NO_CAR_MODE_NS
  check = R.RadarSccCheck(cp_of(), FakeParams())
  assert run(check, packets(0.0, 15.0, MOVED), ELM327) is None and check.start_ns is None and check.result is None
  check = R.RadarSccCheck(cp_of(), FakeParams())
  t = run(check, packets(0.0, 125.0, JOINED), ELM327)
  assert t is not None and t > R.NO_CAR_MODE_NS and check.result == "noCarMode" and check.writes == 0


@pytest.mark.parametrize("saved,result,writes", [
  ({"version": 1, "car": "KIA_SORENTO", "moved": True, "hz": {}}, "moved", 0),
  ({"version": 1, "car": "KIA_SORENTO", "moved": False, "hz": {}}, "stock", 0),
  ({"version": 1, "car": "KIA_SORENTO", "moved": False, "hz": {}}, "moved", 1),
  ({"version": 1, "car": "KIA_SORENTO", "moved": True, "hz": {}}, "stock", 1),
  ({"version": 1, "car": "HYUNDAI_SONATA_LF", "moved": True, "hz": {}}, "moved", 1),
  (None, "moved", 1),
])
def test_kept_once_per_change(saved, result, writes):
  params = FakeParams(saved)
  check = R.RadarSccCheck(cp_of(moved=bool(saved and saved["moved"])), params)
  run(check, packets(0.0, 5.0, MOVED if result == "moved" else STOCK))
  assert check.result == result and len(params.puts) == writes
  assert R.read_radar_scc_moved(params) == (result == "moved")


@pytest.mark.parametrize("saved,moved", [
  (None, False), ({"version": 1, "car": "KIA_SORENTO", "moved": True}, True), ({"version": 1, "moved": False}, False),
  ({"version": 2, "moved": True}, False), ({"version": 1, "moved": "yes"}, False), ("moved", False), (True, False),
])
def test_read_kept_result(saved, moved):
  assert R.read_radar_scc_moved(FakeParams(saved)) == moved
  assert not R.read_radar_scc_moved(FakeParams(raises=True))


def platforms(test):
  return [p for p in CAR if test(int(p.config.flags))]


def test_only_the_cars_of_decision_1a_are_checked():
  F = HyundaiFlags
  assert R.radar_scc_check_supported(cp_of())
  assert R.radar_scc_check_supported(cp_of(moved=True))  # on the moved path too: a radar back on bus 0 turns it off
  assert R.radar_scc_check_supported(cp_of(moved=True, alpha_long=True))
  assert not R.radar_scc_check_supported(cp_of(fp=can_fingerprint(fca=False)))
  for platform in platforms(lambda f: f & F.UNSUPPORTED_LONGITUDINAL and not f & (F.LEGACY | F.CANFD)):
    assert R.radar_scc_check_supported(cp_of(platform)), platform
  others = (platforms(lambda f: f & F.LEGACY) + platforms(lambda f: f & F.CAMERA_SCC) +
            platforms(lambda f: not f & (F.UNSUPPORTED_LONGITUDINAL | F.LEGACY | F.CANFD))[:6] + platforms(lambda f: f & F.CANFD)[:6])
  for platform, fp in itertools.product(others, (can_fingerprint(), angle_fingerprint())):
    assert not R.radar_scc_check_supported(cp_of(platform, fp, moved=True)), platform
  CP = cp_of()
  CP.passive = True
  assert not R.radar_scc_check_supported(CP)
  CP = cp_of()
  CP.dashcamOnly = True
  assert not R.radar_scc_check_supported(CP)


# ***** card *****

@pytest.fixture
def device(monkeypatch):
  monkeypatch.setattr(messaging, "sub_sock", lambda *args, **kwargs: None)
  monkeypatch.setattr(messaging, "SubMaster", lambda *args, **kwargs: SimpleNamespace())
  monkeypatch.setattr(messaging, "PubMaster", lambda *args, **kwargs: SimpleNamespace(sock={"sendcan": None}))
  monkeypatch.setattr(kova_card, "publish_applied_cruise_sync", lambda enabled: None)
  monkeypatch.setattr(card.messaging, "recv_one_retry", lambda sock: SimpleNamespace(can=[1]))
  with OpenpilotPrefix():
    params = Params()
    params.put_bool("OpenpilotEnabledToggle", True, block=True)  # a comma that controls (not passive)
    yield params
    kova_params_cache._shared = None  # the readers' shared cache keeps the last Params handle (card's)
    gc.collect()  # card's Params handles end here, inside the prefix, so their non-blocking writes land before it goes


def started(monkeypatch, CP):
  seen = {}

  def get_car(*args, **kwargs):
    seen.update(kwargs)
    return CarInterface(CP)

  monkeypatch.setattr(card, "get_car", get_car)
  c = card.Car()
  return c, seen


def test_card_passes_the_kept_result_to_get_car(device, monkeypatch):
  c, seen = started(monkeypatch, cp_of())
  assert seen == {"kova_radar_scc_moved": False} and c.radar_scc_check is not None
  device.put(R.PARAM, {"version": 1, "car": "KIA_SORENTO", "moved": True, "hz": {}}, block=True)
  c, seen = started(monkeypatch, cp_of(moved=True))
  assert seen == {"kova_radar_scc_moved": True} and c.radar_scc_check is not None and c.radar_scc_check.saved["moved"]
  # a car outside decision 1 A: no check (nothing counted)
  c, seen = started(monkeypatch, cp_of(CAR.HYUNDAI_IONIQ_9, angle_fingerprint(), moved=True))
  assert seen == {"kova_radar_scc_moved": True} and c.radar_scc_check is None
  # a made-without-__init__ Car has none
  assert object.__new__(card.Car).radar_scc_check is None


def test_card_step_feeds_the_check_until_it_is_over(device, monkeypatch):
  c, _ = started(monkeypatch, cp_of())
  check = c.radar_scc_check
  # card's own lines (state_update, after self.sm.update(0)), stepped here with the packets one by one
  for t, frames in packets(0.0, 3.0, MOVED):
    if c.radar_scc_check is not None and c.radar_scc_check.update([(t, frames)], CAR_MODE):
      c.radar_scc_check = None
  assert check.result == "moved" and c.radar_scc_check is None and check.writes == 1
  src = Path(card.__file__).read_text() + Path(kova_card.__file__).read_text()  # kova_up10_1215 3부: card + its addon
  assert "if self.radar_scc_check is not None and self.radar_scc_check.update(can_list, self.sm['pandaStates']):" in src
  assert "kova_radar_scc_moved=read_radar_scc_moved(self.params))" in src


# ***** decision 4 A: the automatic cruise of Hyundai/Kia CAN cars *****

def old_supported(cp):
  # before kova_sorentolongimpl_1207 (bridges/auto_engage_runtime.py:208, setting_conditions.py:101)
  return bool(cp.openpilotLongitudinalControl and not (cp.pcmCruise or cp.dashcamOnly or cp.passive or cp.notCar))


def test_can_cars_with_openpilot_longitudinal_show_the_automatic_cruise_unsupported(tmp_path, monkeypatch):
  from openpilot.kovapilot.config import auto_engage_settings
  monkeypatch.setattr(auto_engage_settings, "status_path", lambda: tmp_path / "auto-engage.json")
  params = SimpleNamespace(get=lambda key, **kwargs: None)
  can_long = [cp_of(moved=True, alpha_long=True),
              cp_of(next(p for p in platforms(lambda f: not f & (HyundaiFlags.CANFD | HyundaiFlags.LEGACY |
                                                                  HyundaiFlags.UNSUPPORTED_LONGITUDINAL))), alpha_long=True)]
  for cp in can_long:
    assert cp.openpilotLongitudinalControl and not cp.flags & HyundaiFlags.CANFD and old_supported(cp)
    assert not openpilot_auto_engage_capable(cp) and not auto_cruise_capable(cp)
    assert not AutoEngageRuntime(cp, params).supported
    states = condition_states(car_facts(cp), release_branch=False, longitudinal_saved=True, disengage_on_accelerator=False)
    assert states["autoCruiseCapable"] == "unsupported"
  # CAN FD openpilot longitudinal: as before
  canfd = cp_of(CAR.HYUNDAI_IONIQ_9, angle_fingerprint(), alpha_long=True)
  assert canfd.openpilotLongitudinalControl and openpilot_auto_engage_capable(canfd) and AutoEngageRuntime(canfd, params).supported
  # the stock automatic cruise: as before
  stock = cp_of(CAR.HYUNDAI_IONIQ_9, angle_fingerprint(), alpha_long=False)
  assert apply_stock_auto_cruise(stock, True) and stock.alternativeExperience & ALTERNATIVE_EXPERIENCE.STOCK_AUTO_CRUISE
  assert auto_cruise_capable(stock) and not openpilot_auto_engage_capable(stock)
  # other brands, and the made-up cars of the automatic cruise tests (no brand): as before
  for cp in (SimpleNamespace(brand="toyota", openpilotLongitudinalControl=True, pcmCruise=False, dashcamOnly=False, passive=False,
                             notCar=False),
             SimpleNamespace(brand="", openpilotLongitudinalControl=True, pcmCruise=False, dashcamOnly=False, passive=False,
                             notCar=False)):
    assert openpilot_auto_engage_capable(cp) == old_supported(cp) is True


def test_only_hyundai_can_openpilot_longitudinal_changes():
  changed = set()
  for platform, fp, alpha_long, moved in itertools.product(sorted(CAR, key=str), (can_fingerprint(), angle_fingerprint()),
                                                           (False, True), (False, True)):
    cp = cp_of(platform, fp, alpha_long, moved)
    old, new = old_supported(cp), openpilot_auto_engage_capable(cp)
    if new != old:
      assert old and not new and not cp.flags & HyundaiFlags.CANFD, platform
      changed.add(str(platform))
    elif cp.flags & HyundaiFlags.CANFD:
      assert new == old
  # the CAN cars that take openpilot longitudinal today, and the five of decision 1 A when moved
  assert "KIA_SORENTO" in changed and not any(CAR[p].config.flags & HyundaiFlags.CANFD for p in changed)
