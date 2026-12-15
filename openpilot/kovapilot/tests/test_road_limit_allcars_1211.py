"""KOVA kova_teslanavlimitimpl_1211 (janpoo 2026-12-11 08:28:36 "제어에 대한 연산은 같은 로직과 기준을 쓰고 차량으로 보내는 방식만
달리하면 되지 않나? ... 도로제한에서는 3초 뒤 부드럽게나 1.2m/s 중 부드럽게 줄여지는 방안으로 모든 차량을 통일하자", 08:15:59 1B·2A·3A·4B,
08:39:52 Hyundai/Kia B too, 09:13:08 "1. B 2.A 3. A 4.응"): the road speed limit sync is one calculation for every car, the car split
only in how it reaches the car (stock_plan.road_limit_path).

- Every car: the same limit held 3 s -> the target T = the lower of the driver's number D and the limit; a higher limit held 3 s
  -> T back up to D (never over it); a lost limit and engaging again keep T; the driver's change leaves it alone while that
  limit lasts.
- Hyundai/Kia openpilot longitudinal: the set speed number is T (the cluster and the comma screen) - as before, now also back up.
- Tesla openpilot longitudinal (the car keeps the TACC number): the planner's vCruise = min(TACC, T) and the comma screen
  vCruiseCluster = T; the TACC number stays. The wheel moves T as much as the TACC number (TACC 100, limit 80: - 79, + 81).
- plannerd's road limit cap (1.2 m/s^2 from the first report) is on no car: the car slows through its cruise target 3 s after.
- Off (0, the default) and openpilot longitudinal off: as before on every car.

KOVA: 도로 제한 속도 모든 차 한 계산 새 시험 — 같은 입력에 현대·테슬라 목표 같음·보내는 것만 다름, 1B 되돌림(D 위로 0), 테슬라 휠
누른 만큼·목표 ≤ TACC, 도로 제한 상한 모든 차 0, 끔·콤마 종방향 끔 = 지금 그대로, 링크 조건.
"""
import random
from pathlib import Path
from types import SimpleNamespace

import pytest

from opendbc.car.structs import car
from openpilot.common.constants import CV
from openpilot.kovapilot.bridges.cruise_accelerator_sync import CruiseAcceleratorSyncBridge
from openpilot.kovapilot.bridges.road_limit_sync import RoadLimitSyncBridge, road_limit_sync_supported
from openpilot.kovapilot.config import setting_conditions as sc
from openpilot.kovapilot.config.kova_params import ROAD_LIMIT_SYNC_KEY, load_bundled_catalog
from openpilot.kovapilot.longitudinal.road_limit_sync import (BACK_UP_REACH_KPH, OFF, ON, SET_EPS_KPH, RoadLimitSync, RoadLimitTarget,
                                                            limit_number, limit_set_kph)
from openpilot.kovapilot.longitudinal.stock_plan import (ROAD_LIMIT_NONE, ROAD_LIMIT_SET_SPEED, ROAD_LIMIT_TARGET,
                                                       road_limit_cap_allowed, road_limit_path)
from openpilot.kovapilot.tests.test_road_limit_sync import NAV_NS, STEP_NS, Card, engaged_at, navigation_reader, synced
from openpilot.selfdrive.car.cruise import V_CRUISE_MIN, VCruiseHelper

HYUNDAI = car.CarParams(brand="hyundai", openpilotLongitudinalControl=True, pcmCruise=False)
TESLA = car.CarParams(brand="tesla", openpilotLongitudinalControl=True, pcmCruise=True, alphaLongitudinalAvailable=True)
PLANNERD = Path(__file__).resolve().parents[2] / "selfdrive" / "controls" / "plannerd.py"


class TeslaCard(Card):
  """card.Car.state_update on a Tesla CarParams (PCM cruise, the TACC number in cruiseState.speed) with the test_road_limit_sync
  fake CAN, 100 Hz clock and kovaNavigation every 0.2 s."""

  def __init__(self, monkeypatch, *, mode=ON, is_metric=True):
    super().__init__(monkeypatch, mode=mode, is_metric=is_metric)
    instance = self.car
    instance.CP = TESLA
    instance.v_cruise_helper = VCruiseHelper(instance.CP)
    instance.cruise_accelerator_sync = CruiseAcceleratorSyncBridge(instance.v_cruise_helper)
    instance.road_limit_sync = RoadLimitSyncBridge(instance.v_cruise_helper, subscribe=False, path=road_limit_path(instance.CP))
    self.tacc = 100.0

  def step(self, speed_kph=100.0, *, enabled=True, buttons=(), brake=False, gas=False, main=True, cluster_ratio=1.0):
    if self.limit is not None and self.now >= self.next_nav_ns:
      self.car.road_limit_sync.receive(navigation_reader(self.limit), self.now)
    if self.now >= self.next_nav_ns:
      self.next_nav_ns += NAV_NS
    self.car.sm["carControl"] = car.CarControl(enabled=enabled, longActive=enabled and not gas)
    state = car.CarState(canValid=True, gasPressed=gas, brakePressed=brake, vEgo=speed_kph * CV.KPH_TO_MS,
                         vEgoCluster=speed_kph * CV.KPH_TO_MS, standstill=speed_kph == 0,
                         cruiseState={"available": main, "enabled": enabled, "speed": max(self.tacc * CV.KPH_TO_MS, 1e-3)},
                         buttonEvents=[{"type": kind, "pressed": pressed} for kind, pressed in buttons])
    self.car.CI = SimpleNamespace(update=lambda _: state)
    out = self.car.state_update()[0]
    self.car.CC_prev = self.car.sm["carControl"]
    self.car.CS_prev = out
    self.now += STEP_NS
    return out

  def wheel(self, kph, **kwargs):
    """The driver's TACC wheel: the TACC number moves by kph."""
    self.tacc += kph
    return self.step(**kwargs)


def tesla_engaged(monkeypatch, tacc, limit, **kwargs):
  drive = TeslaCard(monkeypatch, **kwargs)
  drive.tacc = tacc
  drive.limit = limit
  drive.step(tacc, enabled=False)
  drive.step(tacc)
  return drive


def target(out) -> float:
  """What the planner takes (vCruise, wheel speed units; the cluster ratio is 1 here), to 1e-3 (the TACC number goes through
  a float32 m/s and back)."""
  return round(out.vCruise, 3)


# ---- the car split: one place ---------------------------------------------------------------------------------------------

def test_the_car_split_is_one_place_and_the_old_decision_stays():
  assert road_limit_path(HYUNDAI) == ROAD_LIMIT_SET_SPEED and road_limit_sync_supported(HYUNDAI)
  assert road_limit_path(TESLA) == ROAD_LIMIT_TARGET and not road_limit_sync_supported(TESLA)  # the old decision as before
  # openpilot longitudinal off (Hyundai: PCM cruise; Tesla: commaai lateral only), passive, another PCM brand: no sync
  for cp in (car.CarParams(brand="hyundai", openpilotLongitudinalControl=False, pcmCruise=True),
             car.CarParams(brand="tesla", openpilotLongitudinalControl=False, pcmCruise=True),
             car.CarParams(brand="tesla", openpilotLongitudinalControl=True, pcmCruise=True, passive=True),
             car.CarParams(brand="toyota", openpilotLongitudinalControl=True, pcmCruise=True)):
    assert road_limit_path(cp) == ROAD_LIMIT_NONE and not road_limit_sync_supported(cp), cp.brand
  # the old decision is the set speed path exactly
  for long in (False, True):
    for pcm in (False, True):
      for passive in (False, True):
        cp = car.CarParams(brand="hyundai", openpilotLongitudinalControl=long, pcmCruise=pcm, passive=passive)
        assert (road_limit_path(cp) == ROAD_LIMIT_SET_SPEED) == road_limit_sync_supported(cp)


def test_the_road_limit_cap_is_on_no_car():
  for cp in (HYUNDAI, TESLA, car.CarParams(brand="kia", openpilotLongitudinalControl=True)):
    assert road_limit_cap_allowed(cp) is False
  # plannerd: the road limit runtime gets a cruise speed only through RoadLimitFollow, and that is made on no car now; the
  # camera and speed bump runtimes and their cruise speed are as before
  text = PLANNERD.read_text()
  door = "road_limit_follow = (RoadLimitFollow() if longitudinal_supported and road_limit_sync_supported(CP) and road_limit_cap_allowed(CP)"
  assert door in text
  assert "camera = speed_runtime(CAMERA_KIND, {VEHICLE_SOURCE: STOCK_NAVI_DECEL_MPS2})" in text
  assert "bump = speed_runtime(BUMP_KIND, None)" in text
  assert "road_limit_cruise = road_limit_follow.cruise(cruise_speed, now_ns) if road_limit_follow is not None else None" in text


# ---- Hyundai/Kia: the set speed number is the target -------------------------------------------------------------------------

def test_hyundai_lowers_after_3_s_and_goes_back_up_to_the_driver_number(monkeypatch):
  drive = synced(monkeypatch, 100.0, 100)
  drive.limit = 80
  drive.run(2.9, speed_kph=100.0)
  assert drive.set_kph == 100.0
  out = drive.run(0.4, speed_kph=100.0)
  assert drive.set_kph == 80.0 and out.vCruiseCluster == 80.0 and out.vCruise == 80.0
  drive.limit = 90  # a higher limit, still under D 100: up to 90
  drive.run(2.9, speed_kph=80.0)
  assert drive.set_kph == 80.0
  assert drive.run(0.4, speed_kph=80.0).vCruiseCluster == 90.0
  drive.limit = 120  # over D: back to D 100, never over it
  drive.run(3.5, speed_kph=90.0)
  assert drive.set_kph == 100.0
  assert max(drive.step(100.0).vCruiseCluster for _ in range(1000)) == 100.0


def test_hyundai_a_lost_limit_and_res_keep_the_target_then_a_higher_limit_goes_back(monkeypatch):
  drive = synced(monkeypatch, 100.0, 80)
  assert drive.set_kph == 80.0
  drive.limit = None  # navcamd stopped: kept (3A)
  assert drive.run(10.0, speed_kph=80.0).vCruiseCluster == 80.0
  drive.limit = 80
  drive.run(1.0, speed_kph=80.0, enabled=False)  # CANCEL, then RES back at 80: D 100 kept
  drive.step(80.0, buttons=(("resumeCruise", True),), enabled=False)
  drive.step(80.0, buttons=(("resumeCruise", False),), enabled=False)
  drive.step(80.0)
  assert drive.set_kph == 80.0 and drive.run(5.0, speed_kph=80.0).vCruiseCluster == 80.0
  drive.limit = 100
  assert drive.run(3.5, speed_kph=80.0).vCruiseCluster == 100.0


def test_hyundai_the_driver_number_is_the_new_d(monkeypatch):
  drive = synced(monkeypatch, 100.0, 80)
  drive.press("decelCruise", speed_kph=80.0)  # 79: the driver (left alone while 80 lasts)
  assert drive.set_kph == 79.0 and drive.run(10.0, speed_kph=79.0).vCruiseCluster == 79.0
  drive.limit = 100  # a different limit held 3 s: D is 79 now - nothing over it
  assert max(drive.step(79.0).vCruiseCluster for _ in range(500)) == 79.0
  # a pedal resume at another number is the new D
  drive = synced(monkeypatch, 100.0, 80)
  drive.run(1.0, speed_kph=60.0, enabled=False, brake=True)
  drive.step(60.0, enabled=False)
  drive.step(60.0)
  assert drive.set_kph == 60.0
  drive.limit = 100
  assert max(drive.step(60.0).vCruiseCluster for _ in range(500)) == 60.0


def test_hyundai_off_is_as_before(monkeypatch):
  drive = engaged_at(monkeypatch, 100.0, 80, mode=OFF)
  assert drive.run(10.0, speed_kph=100.0).vCruiseCluster == 100.0
  drive.limit = 120
  assert drive.run(5.0, speed_kph=100.0).vCruiseCluster == 100.0
  assert drive.car.road_limit_sync.policy == RoadLimitSync() and drive.car.road_limit_sync.target == RoadLimitTarget()


# ---- Tesla: the comma target only, the TACC number stays --------------------------------------------------------------------

def test_tesla_lowers_the_comma_target_after_3_s_the_tacc_number_stays(monkeypatch):
  drive = tesla_engaged(monkeypatch, 100.0, 80)
  out = drive.run(2.9)
  assert target(out) == 100.0 and out.vCruiseCluster == 0.0  # as before: the TACC number (no cluster number on a Tesla)
  out = drive.run(0.2)
  assert target(out) == 80.0 and out.vCruiseCluster == 80.0  # the comma screen shows the target (4B)
  # the TACC number untouched
  assert out.cruiseState.speed * CV.MS_TO_KPH == pytest.approx(100.0) and drive.car.v_cruise_helper.v_cruise_kph == pytest.approx(100.0)
  assert all(target(drive.step()) == 80.0 for _ in range(1000))


def test_tesla_and_hyundai_take_the_same_target_from_the_same_inputs(monkeypatch):
  # both cards step in turn on the clock of the last made card (tesla), so the two see the same times
  hyundai, tesla = synced(monkeypatch, 100.0, 100), tesla_engaged(monkeypatch, 100.0, 100)
  tesla.run(3.5)
  for limit, seconds in ((80, 3.4), (None, 5.0), (80, 3.0), (90, 3.4), (0, 2.0), (90, 1.0), (100, 3.4), (60, 3.4), (100, 3.4)):
    hyundai.limit = tesla.limit = limit
    for _ in range(round(seconds * 100)):
      h = hyundai.step(hyundai.set_kph)
      t = tesla.step()
      assert h.vCruiseCluster == target(t), (limit, h.vCruiseCluster, target(t))
    assert tesla.tacc == 100.0 and tesla.car.v_cruise_helper.v_cruise_kph == pytest.approx(100.0)


def test_tesla_wheel_moves_the_target_as_much_and_leaves_it_alone_while_that_limit_lasts(monkeypatch):
  # janpoo 09:13:08 '1. B': TACC 100, limit 80: - once 79, + once 81, the car screen TACC 99 / 101
  drive = tesla_engaged(monkeypatch, 100.0, 80)
  drive.run(3.5)
  out = drive.wheel(-1.0)
  assert target(out) == 79.0 and out.vCruiseCluster == pytest.approx(79.0) and drive.tacc == 99.0
  assert all(target(drive.step()) == 79.0 for _ in range(2000))  # the same limit lasts: left alone
  out = drive.wheel(+1.0)
  out = drive.wheel(+1.0)
  assert target(out) == 81.0 and drive.tacc == 101.0
  assert all(target(drive.step()) == 81.0 for _ in range(2000))
  drive.limit = 90  # a different limit held 3 s: min(TACC, 90) again
  drive.run(2.9)
  assert target(drive.step()) == 81.0
  assert target(drive.run(0.5)) == 90.0
  # under the target nothing changes the TACC number, and a long press (5) moves it as much too
  out = drive.wheel(-5.0)
  assert target(out) == 85.0 and drive.tacc == 96.0


def test_tesla_a_lost_limit_and_tacc_off_on_keep_the_target_a_higher_limit_goes_back_to_tacc(monkeypatch):
  drive = tesla_engaged(monkeypatch, 100.0, 80)
  assert target(drive.run(3.5)) == 80.0
  drive.limit = None
  assert target(drive.run(10.0)) == 80.0  # lost: kept
  drive.limit = 80
  out = drive.run(1.0, enabled=False, brake=True)  # the brake: TACC off, the output as before while off
  assert target(out) == 100.0 and out.vCruiseCluster == 0.0
  drive.step(enabled=False)
  out = drive.step()  # TACC on again at 100: the target 80 kept (3A)
  assert target(out) == 80.0 and out.vCruiseCluster == 80.0
  drive.limit = 100
  out = drive.run(3.5)
  assert target(out) == 100.0 and drive.car.road_limit_sync.target_kph is None  # back to the TACC number: as before
  assert out.vCruiseCluster == 0.0


def test_tesla_the_target_is_never_over_tacc_and_tacc_under_it_is_the_tacc(monkeypatch):
  drive = tesla_engaged(monkeypatch, 100.0, 80)
  drive.run(3.5)
  for _ in range(30):  # the driver takes TACC down to 70: the target down as much, never over TACC
    out = drive.wheel(-1.0)
    assert target(out) <= drive.tacc
  assert drive.tacc == 70.0 and target(out) == 50.0
  # TACC on again at a lower speed than the target: the TACC number
  drive = tesla_engaged(monkeypatch, 100.0, 80)
  drive.run(3.5)
  drive.run(1.0, enabled=False, brake=True)
  drive.tacc = 60.0
  drive.step(60.0, enabled=False)
  out = drive.step(60.0)
  assert target(out) == 60.0 and drive.car.road_limit_sync.target_kph is None


def test_tesla_off_no_limit_and_a_limit_over_tacc_are_as_before(monkeypatch):
  def scene(drive, limit):
    outs = []
    for tacc, seconds in ((100.0, 5.0), (90.0, 3.0), (110.0, 4.0)):
      drive.tacc = tacc
      drive.limit = limit
      outs += [(o.vCruise, o.vCruiseCluster, o.cruiseState.speed) for o in (drive.step() for _ in range(round(seconds * 100)))]
    return outs

  base = scene(tesla_engaged(monkeypatch, 100.0, None, mode=OFF), None)
  assert scene(tesla_engaged(monkeypatch, 100.0, 80, mode=OFF), 80) == base  # off: as before
  assert scene(tesla_engaged(monkeypatch, 100.0, None), None) == base  # on, no limit
  assert scene(tesla_engaged(monkeypatch, 100.0, 120), 120) == base  # on, a limit over TACC


def test_tesla_the_gas_pedal_does_not_matter(monkeypatch):
  drive = tesla_engaged(monkeypatch, 100.0, 80)
  drive.run(3.5)
  assert all(target(drive.step(gas=True)) == 80.0 for _ in range(300))
  assert target(drive.step()) == 80.0


def test_a_short_far_higher_limit_brings_nothing_back_on_every_car(monkeypatch):
  # rlog 7d7 234.58-238.46 (test_road_limit_sync_reach_1207.py:92): 50s, 3.9 s of 120, at 46 km/h - nothing goes back up
  # (120 is over 46 + BACK_UP_REACH_KPH 60); a higher limit within the reach (90) goes back up to D
  assert BACK_UP_REACH_KPH == 60.0
  drive = engaged_at(monkeypatch, 53.0, 50)
  drive.run(3.5, speed_kph=46.0)
  assert drive.set_kph == 50.0
  drive.limit = 120
  assert max(drive.step(46.0).vCruiseCluster for _ in range(390)) == 50.0
  drive.limit = 90
  drive.run(3.5, speed_kph=46.0)
  assert drive.set_kph == 53.0
  tesla = tesla_engaged(monkeypatch, 53.0, 50)  # (one card clock at a time: the last made card's)
  tesla.run(3.5, speed_kph=46.0)
  tesla.limit = 120
  assert max(target(tesla.step(46.0)) for _ in range(390)) == 50.0
  tesla.limit = 90
  tesla.run(3.5, speed_kph=46.0)
  assert target(tesla.step(46.0)) == 53.0


# ---- the calculation alone: random scenes ----------------------------------------------------------------------------------

def test_random_scenes_the_set_speed_path_never_over_the_driver_number():
  rng = random.Random(1211)
  raises = 0
  for _ in range(30):
    sync, calc = RoadLimitSync(), RoadLimitTarget()
    set_kph, limit, engaged_prev = float(rng.randrange(30, 140)), None, False
    for step in range(6000):
      if rng.random() < 0.002:
        limit = rng.choice([None, 0.0, 30.0, 50.0, 60.0, 80.0, 90.0, 100.0, 120.0])
      if rng.random() < 0.001:
        set_kph = float(min(max(set_kph + rng.choice([-10, -1, 1, 10]), 8), 145))  # the driver
      engaged = rng.random() > 0.001
      if engaged and not engaged_prev and rng.random() < 0.3:
        set_kph = float(rng.randrange(20, 120))  # engaged at the current speed (SET, a pedal resume)
      engaged_prev = engaged
      out = calc.set_speed(sync, now_ns=step * STEP_NS, mode=ON, limit_kph=limit, is_metric=True, engaged=engaged,
                           driving=engaged and rng.random() > 0.001, buttons=rng.random() < 0.002, set_kph=set_kph,
                           speed_kph=set_kph)
      if out is not None:
        number = limit_number(limit, True)
        assert number is not None, (out, limit)
        if out > set_kph:  # back up (1B): to the lower of D and the limit, never over D
          raises += 1
          assert out <= calc.driver_kph + SET_EPS_KPH and out == min(calc.driver_kph, limit_set_kph(number, True)), (out, limit)
        else:  # down to the limit, as RoadLimitSync
          assert out == limit_set_kph(number, True) and out < set_kph, (out, set_kph, limit)
        set_kph = out
  assert raises > 0  # the scenes do go back up


def test_random_scenes_the_target_path_never_over_tacc():
  rng = random.Random(12111)
  capped = 0
  for _ in range(30):
    sync, calc = RoadLimitSync(), RoadLimitTarget()
    tacc, limit = float(rng.randrange(30, 140)), None
    for step in range(6000):
      if rng.random() < 0.002:
        limit = rng.choice([None, 0.0, 30.0, 50.0, 60.0, 80.0, 90.0, 100.0, 120.0])
      if rng.random() < 0.001:
        tacc = float(min(max(tacc + rng.choice([-5, -1, 1, 5]), 8), 145))  # the wheel
      engaged = rng.random() > 0.001
      out = calc.target(sync, now_ns=step * STEP_NS, mode=ON, limit_kph=limit, is_metric=True, engaged=engaged,
                        driving=engaged and rng.random() > 0.001, buttons=False, set_kph=tacc, speed_kph=tacc)
      if out is not None:
        capped += 1
        assert engaged and out < tacc and out >= V_CRUISE_MIN, (out, tacc, limit)
  assert capped > 0  # the scenes do take a target under TACC


# ---- the link condition (config/setting_conditions.py, kova_params.json) ---------------------------------------------------

def states(cp, *, saved=False, release=False):
  return sc.condition_states(sc.car_facts(cp), release_branch=release, longitudinal_saved=saved, disengage_on_accelerator=False)


def test_the_link_condition_hyundai_as_before_tesla_with_openpilot_longitudinal():
  hyundai_long = car.CarParams(brand="hyundai", alphaLongitudinalAvailable=True, openpilotLongitudinalControl=True, pcmCruise=False)
  hyundai_stock = car.CarParams(brand="hyundai", alphaLongitudinalAvailable=True, openpilotLongitudinalControl=False, pcmCruise=True)
  tesla_stock = car.CarParams(brand="tesla", alphaLongitudinalAvailable=True, openpilotLongitudinalControl=False, pcmCruise=True)
  toyota_long = car.CarParams(brand="toyota", alphaLongitudinalAvailable=True, openpilotLongitudinalControl=True, pcmCruise=True)
  for cp in (hyundai_long, hyundai_stock, toyota_long):  # not a Tesla: the old condition's value
    for saved in (False, True):
      for release in (False, True):
        s = states(cp, saved=saved, release=release)
        assert s["roadLimitSyncCapable"] == s["openpilotCruiseSpeedOwner"], (cp.brand, saved, release)
  assert states(TESLA)["roadLimitSyncCapable"] == sc.MET and states(TESLA)["openpilotCruiseSpeedOwner"] == sc.UNSUPPORTED
  assert states(tesla_stock)["roadLimitSyncCapable"] == sc.UNMET
  assert states(tesla_stock, saved=True)["roadLimitSyncCapable"] == sc.PENDING_RESTART
  assert states(tesla_stock, release=True)["roadLimitSyncCapable"] == sc.UNSUPPORTED
  assert sc.condition_states(None, release_branch=False, longitudinal_saved=False,
                             disengage_on_accelerator=False)["roadLimitSyncCapable"] == sc.UNKNOWN


def test_the_link_row_on_a_tesla():
  catalog = load_bundled_catalog()
  settings = catalog["settings"]
  sync = next(s for s in settings if s["key"] == ROAD_LIMIT_SYNC_KEY)
  # the definition: the key, off / on, default off, applies at once, its status title and off value as before
  assert (sync["options"], sync["defaultValue"], sync["offValue"], sync["applyPolicy"]) == ([0, 1], 0, 0, "immediate")
  assert sync["statusTitle"] == {"ko": "제한 속도 동기화", "en": "Speed limit sync"}
  assert sync["readers"] == ["openpilot.kovapilot.bridges.road_limit_sync", "openpilot.kovapilot.bridges.camera_runtime"]
  condition = next(c for c in catalog["conditions"] if c["id"] == "roadLimitSyncCapable")
  owner = next(c for c in catalog["conditions"] if c["id"] == "openpilotCruiseSpeedOwner")
  assert condition["guide"] == owner["guide"] and condition["restartGuide"] == owner["restartGuide"]
  tesla_stock = car.CarParams(brand="tesla", alphaLongitudinalAvailable=True, openpilotLongitudinalControl=False, pcmCruise=True)
  for cp, value, visibility in ((TESLA, 1, sc.SHOWN), (TESLA, 0, sc.SHOWN), (tesla_stock, 1, sc.CONDITION_HIDDEN)):
    values = {s["key"]: s["defaultValue"] for s in settings} | {ROAD_LIMIT_SYNC_KEY: value}
    item = sc.evaluate(settings, values, states(cp), catalog["conditions"])[ROAD_LIMIT_SYNC_KEY]
    assert item["visibility"] == visibility, (cp.openpilotLongitudinalControl, value)
    if visibility == sc.CONDITION_HIDDEN:  # 'turn openpilot longitudinal on and start again', once
      assert item["guide"]["ko"].count("다시 시동하기") == 1 and "'openpilot 종방향 제어'를 켜고" in item["guide"]["ko"]


def test_the_description_says_the_new_rules():
  sync = next(s for s in load_bundled_catalog()["settings"] if s["key"] == ROAD_LIMIT_SYNC_KEY)
  ko, en = sync["description"]["ko"], sync["description"]["en"]
  assert "최대 1.2 m/s²" not in ko and "1.2 m/s²" not in en and "제한이 올라도 설정 속도는 그대로" not in ko
  assert "운전자가 정한 설정 속도까지 다시 올리고" in ko and "TACC 숫자는 그대로" in ko and "누른 만큼" in ko
  assert "goes back up to the set speed you chose" in en and "the TACC number on the car screen stays" in en


# ---- the card wiring: off and openpilot longitudinal off are as before ------------------------------------------------------

def test_no_bridge_without_openpilot_longitudinal_and_apply_target_is_a_no_op_on_the_set_speed_path():
  for cp in (car.CarParams(brand="tesla", openpilotLongitudinalControl=False, pcmCruise=True),
             car.CarParams(brand="hyundai", openpilotLongitudinalControl=False, pcmCruise=True)):
    assert road_limit_path(cp) == ROAD_LIMIT_NONE
  helper = VCruiseHelper(HYUNDAI)
  bridge = RoadLimitSyncBridge(helper, subscribe=False)
  assert bridge.path == ROAD_LIMIT_SET_SPEED and bridge.target_kph is None
  cs = car.CarState(vCruise=100.0, vCruiseCluster=100.0)
  bridge.apply_target(cs)
  assert (cs.vCruise, cs.vCruiseCluster) == (100.0, 100.0)
  bridge.target_kph = 80.0  # only a target path sets it; when set, both fields take it
  bridge.apply_target(cs)
  assert (cs.vCruise, cs.vCruiseCluster) == (80.0, 80.0)
