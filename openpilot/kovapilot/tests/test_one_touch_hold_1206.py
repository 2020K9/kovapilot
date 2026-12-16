"""KOVA kova_lcfix_1206: the one-touch hold (steering.lane_change_one_touch_hold, default off). janpoo 2026-12-06 lcclear: with
a one-touch turn signal the automatic lane change waited (a car behind, the rear cell end value) and the turn signal went
off after the stock 7 flashes (5.2 s), ending the lane change; plan 3/3 11:39, decisions 3 B (20 s) and 4 A (off by
default, only with the automatic turn signal 2) with no answer, 5 A (right after the one-touch) janpoo 16:17:06.

modeld's order at the model rate (NavBlinker.driver_blinkers -> AutoLaneChange.update -> DesireHelper.update ->
NavBlinker.update) with a car lamp made of the stock one-touch (STOCK_LAMP_S from the press, received rlogs 5.64-5.70 s
in carState; a tap the other way ends it, drive 000007df 20:36:32), a held stalk, hazards, and the request openpilot sends
(on the next frame, SMOOTH_S after it ends, none while the driver's stalk is pressed as opendbc spas_blinker.py).

  a a one-touch (0.15 s) towards a waiting automatic lane change starts the hold within 0.5 s and the request at once; past
    the stock flashes the wait goes on (DesireHelper preLaneChange) with the same turn signal for the automatic lane change
  b the side clears while holding: the start comes after its wait, the lane change turn signal goes on from there
  c 20 s from the press: the hold ends, the request ends, DesireHelper off, no new turn signal from the dying lamp
  d braking, e steering the other way (cancelled), f the other stalk 0.15 s, j disengaging, the MAIN off, out of Drive, the
    stalk value unknown, below 30 km/h, k a crossing by hand: the hold ends and the request does not come back; a hold that
    ends while the stock one-touch still flashes hands that lamp back to the driver (the wait ends with it, as before)
  g the same stalk again: a new hold from that one-touch (20 s from it), the wait goes on without a gap
  h a held stalk, i a lamp without the driver's stalk: no hold
  l the setting off, the lane change 1, the automatic turn signal 1, cars without the SPAS turn signal or the blind-spot
    monitor, hazards: as before (no request while waiting, the wait ends with the stock lamp)
  m the definition: off value 0, the conditions and the one judgement, the same on the car
The tests of l (and the module values) are written so they also run against the code before the change; a-k and m need the
new code (they fail there).
KOVA: 원터치로 자동 차선 변경을 기다리면 우리 방향지시등으로 이어 켜 기다림 유지(누른 때부터 20초), 끝나면 끄고 다시 안 켬. 끄면 그대로.
"""
import itertools
from types import SimpleNamespace

import pytest

from opendbc.car.hyundai.values import HyundaiFlags
from opendbc.car.structs import car
from openpilot.cereal import custom  # KOVA kova_up10_1215 3부: our capnp types are in custom.capnp
from openpilot.cereal import log
from openpilot.common.realtime import DT_MDL
from openpilot.kovapilot.config import setting_conditions as sc
from openpilot.kovapilot.config.kova_params import load_bundled_catalog
from openpilot.kovapilot.lateral.auto_lane_change import MODE_AUTO, AutoLaneChange
from openpilot.kovapilot.navigation.nav_blinker import MODE_LANE, NavBlinker
from openpilot.kovapilot.tests.test_auto_lane_change import model, no_tracks
from openpilot.kovapilot.tests.test_rear_cell_lane_change import cell, cells
from openpilot.kovapilot.tests.test_settings_structure import FakeParams
from openpilot.selfdrive.controls.lib.desire_helper import DesireHelper
# KOVA kova_adrvonly2_1210 (proposed): the KOVA flags are in CarParams.kovaFlags
from openpilot.kovapilot.tests.kova_flags_compat_1210 import KOVA_0X1EA_CAR, kova_spas

LCS, LCD, TS = log.LaneChangeState, log.LaneChangeDirection, custom.KovaTurnSignal
DM = log.DriverMonitoringState
KDM = custom.KovaDriverMonitoring  # kova_up10_1215 5부 B: the off reason is in kovaDriverMonitoring
KEY = "steering.lane_change_one_touch_hold"
SEC = 1_000_000_000
STOCK_LAMP_S = 5.7  # carState lamp of the stock one-touch from the press (received rlogs 5.64-5.70 s)
SMOOTH_S = 0.5  # carState keeps the lamp this long after the last flash (opendbc update_blinker_from_lamp 50 at 100 Hz)
TAP_S = 0.15  # a one-touch stalk (0.11-0.27 s measured)
HOLD_MAX_S = 20.0  # decision 3 B
REAR_WAIT_M = 18.0  # a car in the rear cell that keeps the start waiting (rear_cells_wait), not near and not closing
SESSION_CONFIGS = [SimpleNamespace(safetyModel="hyundaiCanfd", safetyParam=2048)]
ON = {"steering.lane_change_mode": 2, "steering.auto_blinker": 2, KEY: 1}


def hold_cp(spas=True, bsm=True):
  """IONIQ 9 like: the blind-spot monitor, radar used, the SPAS turn signal and this session's panda flag."""
  return SimpleNamespace(brand="hyundai", passive=False, dashcamOnly=False, notCar=False,
                         # KOVA kova_adrvonly2_1210 (proposed, janpoo 12/10 10:17 '가'): janpoo's car, the camera SCC 0x1EA car
                         flags=(HyundaiFlags.HAS_BSM.value if bsm else 0) | HyundaiFlags.CANFD_CAMERA_SCC.value,
                         radarUnavailable=False, kovaFlags=kova_spas(spas) | KOVA_0X1EA_CAR,
                         safetyConfigs=SESSION_CONFIGS, minSteerSpeed=0.0)


def capnp_cp(spas=True, bsm=True):
  """The same as CarParams (the one judgement reads the car facts from it)."""
  # KOVA kova_adrvonly2_1210 (proposed, janpoo 12/10 10:17 '가'): janpoo's car, the camera SCC 0x1EA car
  cp = car.CarParams.new_message(brand="hyundai", flags=(HyundaiFlags.HAS_BSM.value if bsm else 0) | HyundaiFlags.CANFD_CAMERA_SCC.value,
                                 radarUnavailable=False, kovaFlags=KOVA_0X1EA_CAR)
  cp.kovaFlags = (cp.kovaFlags & ~kova_spas(True)) | kova_spas(spas)
  configs = cp.init("safetyConfigs", 1)
  configs[0].safetyModel = "hyundaiCanfd"
  configs[0].safetyParam = 2048
  return cp


class Car:
  """hold None: the code's default (no fixed value, off without params); 1 / 0 fixes it (the new code only)."""

  def __init__(self, hold=None, cp=None, params=None, kph=80.0, rear=REAR_WAIT_M):
    cp = cp if cp is not None else hold_cp()
    kwargs = {} if hold is None else {"one_touch_hold": hold}
    if params is not None:
      self.alc = AutoLaneChange(cp, params, **kwargs)
      self.nb = NavBlinker(cp, params)
    else:
      self.alc = AutoLaneChange(cp, mode=MODE_AUTO, **kwargs)
      self.nb = NavBlinker(cp, mode=MODE_LANE)
    if hasattr(self.alc, "one_touch_hold"):
      self.nb.hold_source = self.alc.one_touch_hold  # as modeld
    self.dh = DesireHelper()
    self.cs = SimpleNamespace(vEgo=kph / 3.6, leftBlinker=False, rightBlinker=False, leftBlinkerStalk=False,
                              rightBlinkerStalk=False, blinkerStalkFresh=True, steeringPressed=False, steeringTorque=0.0,
                              steeringAngleDeg=0.0, leftBlindspot=False, rightBlindspot=False, blindspotFresh=True,
                              brakePressed=False, gearShifter="drive", buttonEvents=[], cruiseState=SimpleNamespace(available=True),
                              standstill=False, steerFaultTemporary=False, steerFaultPermanent=False,
                              sideCells=cells(left=cell(True, rear)) if rear is not None else cells())
    self.cc = SimpleNamespace(enabled=True, latActive=True, orientationNED=[0.0, 0.0, 0.0])
    self.dm = SimpleNamespace(disableReason=KDM.DisableReason.none, alertLevel=DM.AlertLevel.none)
    self.ss = SimpleNamespace(active=True, alwaysOnLateralDriverOff=False, alwaysOnLateralActive=False)
    self.t, self.now, self.offset, self.prob = 0.0, 10 * SEC, 0.0, 0.0
    self.stock = {"left": -1.0, "right": -1.0}  # t the stock one-touch lamp ends (carState)
    self.held = {"left": False, "right": False}
    self.req_until = {"left": -1.0, "right": -1.0}  # t the lamp of openpilot's request ends (carState)
    self.hazard = False
    self.press = None
    self.log = []
    self.seconds(3.0)  # the blind spot clear long enough
    self.log = []

  def set_lamps(self):
    for side in ("left", "right"):
      on = self.hazard or self.held[side] or self.t < self.stock[side] or self.t <= self.req_until[side]
      setattr(self.cs, side + "Blinker", bool(on))

  def step(self, n=1):
    for _ in range(n):
      self.t += DT_MDL
      self.now += int(round(DT_MDL * SEC))
      self.set_lamps()
      sm = {"carState": self.cs, "carControl": self.cc, "driverMonitoringState": self.dm, "kovaDriverMonitoring": self.dm, "radarTracks": no_tracks()}
      driver = self.nb.driver_blinkers(self.cs)
      self.alc.update(sm, model(self.offset), self.dh.lane_change_state, self.prob, driver)
      self.dh.update(driver, self.cc.latActive, self.prob, self.alc)
      signal = self.nb.update(sm, self.now, self.dh.lane_change_state, self.dh.lane_change_direction)
      self.alc.publish_state(self.dh.lane_change_state)
      pressed = self.cs.leftBlinkerStalk or self.cs.rightBlinkerStalk
      for side, ts in (("left", TS.left), ("right", TS.right)):
        if signal == ts and not pressed:  # opendbc spas_blinker: no request while the driver's stalk is pressed
          self.req_until[side] = self.t + DT_MDL + SMOOTH_S
      self.log.append(SimpleNamespace(t=self.t, st=self.dh.lane_change_state, dir=self.dh.lane_change_direction, signal=signal,
                                      hold=getattr(self.alc, "hold_dir", LCD.none), lamp=(self.cs.leftBlinker, self.cs.rightBlinker),
                                      driver=(bool(driver.leftBlinker), bool(driver.rightBlinker)), frames=self.alc.blinker_frames))

  def seconds(self, s):
    self.step(int(round(s / DT_MDL)))

  def stalk(self, side, on):
    setattr(self.cs, side + "BlinkerStalk", on)

  def tap(self, side, s=TAP_S):
    """A one-touch: the stalk on for s, then back; the stock lamp flashes STOCK_LAMP_S from the press, a tap the other way
    ends the other side's flashes instead."""
    other = "right" if side == "left" else "left"
    if self.t < self.stock[other]:
      self.stock[other] = self.t + SMOOTH_S
    else:
      self.stock[side] = self.t + STOCK_LAMP_S
    self.press = self.t
    self.stalk(side, True)
    self.seconds(s)
    self.stalk(side, False)

  def hold_stalk(self, side, s):
    self.press = self.t
    self.held[side] = True
    self.stalk(side, True)
    self.seconds(s)
    self.stalk(side, False)
    self.held[side] = False
    self.stock[side] = self.t + SMOOTH_S

  def after(self, t, frames=2):
    return [r for r in self.log if r.t > t + (frames - 0.5) * DT_MDL]


def hold_start(c):
  return next(r.t for r in c.log if r.hold == LCD.left)


def hold_end(c, start):
  return next(r.t for r in c.log if r.t > start and r.hold == LCD.none)


def gone_for_good(rows):
  """No request, DesireHelper off, no driver turn signal on that side."""
  return all(r.signal == TS.none and r.st == LCS.off and not r.driver[0] for r in rows)


def ends_as_before(c, end):
  """A hold that ended while the stock one-touch still flashes: the request stays off and the hold does not come back, the
  stock lamp is the driver's as without the hold (the wait ends with it) and no lane change starts."""
  after = c.after(end)
  assert all(r.signal == TS.none and r.hold == LCD.none for r in after)
  off = next(r.t for r in after if r.st == LCS.off)
  assert off - c.press == pytest.approx(STOCK_LAMP_S + DT_MDL, abs=2 * DT_MDL)
  assert all(r.st == LCS.off for r in c.log if r.t > off)
  assert not any(r.st == LCS.laneChangeStarting for r in c.log)


# ---- a / b: the hold keeps the wait and the start comes from it

def test_hold_starts_at_once_and_keeps_the_wait_past_the_stock_flashes():
  c = Car(hold=1)
  c.tap("left")
  c.seconds(STOCK_LAMP_S + 2.0)
  start = hold_start(c)
  assert start - c.press <= 0.5  # right after the one-touch (decision 5 A)
  assert next(r.t for r in c.log if r.signal == TS.left) == start  # the request in that frame
  assert c.dh.lane_change_state == LCS.preLaneChange and c.alc.hold_dir == LCD.left
  assert c.alc.block_reason(LCD.left) == "rear_cells_wait"
  frames = [r.frames for r in c.log]
  assert all(b == a + 1 for a, b in zip(frames, frames[1:], strict=False))  # one turn signal for the automatic lane change all along
  assert all(r.lamp[0] and r.driver[0] and r.st == LCS.preLaneChange for r in c.log)


def test_hold_starts_the_lane_change_once_the_side_clears():
  c = Car(hold=1)
  c.prob = 0.9  # the model goes along once it starts
  c.tap("left")
  c.seconds(8.0)
  assert c.dh.lane_change_state == LCS.preLaneChange
  cleared = c.t
  c.cs.sideCells = cells()  # the car behind has gone
  c.seconds(2.0)
  start = next(r.t for r in c.log if r.st == LCS.laneChangeStarting)
  assert 0.9 <= start - cleared <= 1.15  # REAR_CELL_KEEP_TIME after it left
  assert c.alc.hold_dir == LCD.none and c.alc.hold_end == "started"
  assert all(r.lamp[0] for r in c.log)  # no gap from the press through the lane change
  assert all(r.signal == TS.left for r in c.log if r.t >= start)  # the lane change turn signal goes on


# ---- c / d / e / f / j / k: the hold ends and the signal does not come back

def test_hold_ends_20_s_after_the_press():
  c = Car(hold=1)
  c.tap("left")
  c.seconds(HOLD_MAX_S + 8.0)
  start = hold_start(c)
  end = hold_end(c, start)
  assert end - c.press == pytest.approx(HOLD_MAX_S, abs=2 * DT_MDL) and c.alc.hold_end == "time"
  assert gone_for_good(c.after(end))
  assert not any(r.st == LCS.laneChangeStarting for r in c.log)


def test_brake_ends_the_hold():
  c = Car(hold=1)
  c.tap("left")
  c.seconds(2.0)
  c.cs.brakePressed = True
  c.step()
  c.cs.brakePressed = False
  end = c.t
  c.seconds(8.0)
  assert c.alc.hold_end == "cancelled"
  ends_as_before(c, end)


def test_steering_the_other_way_ends_the_hold():
  c = Car(hold=1)
  c.tap("left")
  c.seconds(2.0)
  c.cs.steeringPressed, c.cs.steeringTorque = True, -150.0  # to the right (left positive): against the left lane change
  c.step(2)
  c.cs.steeringPressed, c.cs.steeringTorque = False, 0.0
  end = c.t - DT_MDL
  c.seconds(8.0)
  assert c.alc.hold_end == "cancelled"
  ends_as_before(c, end)


def test_the_other_stalk_ends_the_hold():
  # drive 000007df 20:36:30: a one-touch, 2.1 s later the other stalk 0.15 s
  c = Car(hold=1)
  c.tap("left")
  c.seconds(2.0)
  end = c.t + DT_MDL
  c.tap("right")
  c.seconds(8.0)
  assert c.alc.hold_end == "opposite_stalk"
  after = c.after(end)
  assert all(r.signal == TS.none and r.hold == LCD.none for r in after)  # the request is off and does not come back
  off = next(r.t for r in after if r.st == LCS.off)
  assert off - end <= SMOOTH_S + 2 * DT_MDL  # the other stalk ends the stock flashes: the wait ends with the lamp, as before
  assert all(r.st == LCS.off for r in c.log if r.t > off)
  assert not any(r.hold == LCD.right for r in c.log)


@pytest.mark.parametrize("what,reason", [("disengage", "not_engaged"), ("main", "main_off"), ("gear", "gear"),
                                         ("stale", "stalk_unknown"), ("slow", "not_waiting")])
def test_disengaging_main_gear_stale_stalk_and_slow_end_the_hold(what, reason):
  c = Car(hold=1)
  c.tap("left")
  c.seconds(STOCK_LAMP_S + 1.0)  # past the stock flashes: the lamp is the request's only
  end = c.t + DT_MDL
  if what == "disengage":
    c.cc.enabled = False
  elif what == "main":
    c.cs.cruiseState.available = False
  elif what == "gear":
    c.cs.gearShifter = "neutral"
  elif what == "stale":
    c.cs.blinkerStalkFresh = False
  else:
    c.cs.vEgo = 25.0 / 3.6
  c.seconds(6.0)
  assert c.alc.hold_end == reason
  assert gone_for_good(c.after(end, frames=3))


def test_crossing_by_hand_ends_the_hold():
  c = Car(hold=1)
  c.tap("left")
  c.seconds(3.0)
  c.offset = -2.2  # the car centre 0.4 m past the left line while it waits (CROSSED_PAST 0.3)
  c.step()
  assert c.alc.hold_end == "used" and c.alc.hold_dir == LCD.none
  end = c.t
  c.seconds(6.0)
  assert all(r.signal == TS.none and r.hold == LCD.none for r in c.after(end))
  assert not any(r.st == LCS.laneChangeStarting for r in c.log)


def test_an_early_end_hands_the_stock_lamp_back():
  # replay 000007db 16:36:39: a hold that ended at 4.95 s (a one-frame crossing sign) masked the stock lamp and ended the wait
  # the code before went on with to a start at 5.7 s; within the stock flashes the lamp is the driver's again, as without it
  starts = {}
  for hold in (None, 1):
    c = Car(hold=hold)
    c.tap("left")
    c.seconds(2.0)
    c.cs.blinkerStalkFresh = False  # the stalk value unknown for one frame: the hold ends
    c.step()
    c.cs.blinkerStalkFresh = True
    c.seconds(1.0)
    c.cs.sideCells = cells()  # the car behind has gone, within the stock flashes
    c.prob = 0.9
    c.seconds(2.5)
    starts[hold] = next((r.t for r in c.log if r.st == LCS.laneChangeStarting), None)
    if hold == 1:
      assert c.alc.hold_end == "stalk_unknown"
  assert starts[None] is not None and starts[1] == starts[None]


# ---- g / h / i

def test_the_same_stalk_again_holds_anew():
  c = Car(hold=1)
  c.tap("left")
  first = c.press
  c.seconds(15.0)
  c.tap("left")
  second = c.press
  c.seconds(HOLD_MAX_S + 3.0)
  assert any(r.hold == LCD.left for r in c.log if r.t > first + HOLD_MAX_S + 1.0)  # past the first one's 20 s
  end = max(r.t for r in c.log if r.hold == LCD.left) + DT_MDL
  assert end - second == pytest.approx(HOLD_MAX_S, abs=2 * DT_MDL) and c.alc.hold_end == "time"
  waited = [r for r in c.log if r.t < end]
  assert all(r.st == LCS.preLaneChange and r.lamp[0] and r.driver[0] for r in waited)  # no gap at the second one-touch
  frames = [r.frames for r in waited]
  assert all(b == a + 1 for a, b in zip(frames, frames[1:], strict=False))  # the same turn signal for the automatic lane change
  assert gone_for_good(c.after(end))


def test_a_held_stalk_starts_no_hold():
  c = Car(hold=1)
  c.hold_stalk("left", 3.0)
  c.seconds(3.0)
  assert all(r.hold == LCD.none and r.signal == TS.none for r in c.log)
  assert c.dh.lane_change_state == LCS.off  # the lamp went off after the stalk: the wait ended as before


def test_a_lamp_without_the_drivers_stalk_starts_no_hold():
  # a lamp the driver's stalk did not light (as the navigation turn signal of drive 000007e1 23:54:44)
  c = Car(hold=1)
  c.stock["left"] = c.t + STOCK_LAMP_S
  c.seconds(STOCK_LAMP_S + 1.0)
  assert all(r.hold == LCD.none and r.signal == TS.none for r in c.log)
  assert c.dh.lane_change_state == LCS.off


def test_the_hold_runs_from_the_saved_setting():
  c = Car(params=FakeParams(ON), cp=capnp_cp())
  c.tap("left")
  c.seconds(STOCK_LAMP_S + 1.0)
  assert c.alc.hold_dir == LCD.left and c.dh.lane_change_state == LCS.preLaneChange


# ---- l: as before (also with the code before the change)

AS_BEFORE = [
  ("off", {"steering.lane_change_mode": 2, "steering.auto_blinker": 2, KEY: 0}, True, True),
  ("lane change 1", {"steering.lane_change_mode": 1, "steering.auto_blinker": 2, KEY: 1}, True, True),
  ("automatic turn signal 1", {"steering.lane_change_mode": 2, "steering.auto_blinker": 1, KEY: 1}, True, True),
  ("no SPAS turn signal", ON, False, True),
  ("no blind-spot monitor", ON, True, False),
]


@pytest.mark.parametrize("name,values,spas,bsm", AS_BEFORE, ids=[a[0] for a in AS_BEFORE])
def test_without_the_hold_running_it_is_as_before(name, values, spas, bsm):
  c = Car(params=FakeParams(values), cp=capnp_cp(spas, bsm))
  c.tap("left")
  c.seconds(STOCK_LAMP_S + 3.0)
  assert all(r.signal == TS.none and r.hold == LCD.none for r in c.log)  # no request while it waits
  off = next(r.t for r in c.log if r.st == LCS.off)
  assert off - c.press == pytest.approx(STOCK_LAMP_S + DT_MDL, abs=2 * DT_MDL)  # the wait ends with the stock lamp
  assert not any(r.st == LCS.laneChangeStarting for r in c.log)


def test_hazards_start_no_hold():
  c = Car(params=FakeParams(ON), cp=capnp_cp())
  c.hazard = True
  c.tap("left")
  c.seconds(3.0)
  assert all(r.signal == TS.none and r.hold == LCD.none and r.st == LCS.off for r in c.log)


# ---- m: the definition and the one judgement

def test_the_setting_definition_and_the_one_judgement():
  from openpilot.kovapilot.gateway import runtime_states
  from openpilot.kovapilot.lateral.auto_lane_change import running_one_touch_hold
  catalog = load_bundled_catalog()
  setting = next(s for s in catalog["settings"] if s["key"] == KEY)
  assert (setting["type"], setting["control"], setting["options"], setting["defaultValue"], setting["offValue"],
          setting["applyPolicy"], setting["readers"]) == ("enum", "switch", [0, 1], 0, 0, "immediate",
                                                          ["openpilot.kovapilot.lateral.auto_lane_change"])
  assert setting["title"]["ko"] == "자동 차선 변경 원터치 방향지시등 유지"  # KOVA kova_lcsub_1210 (janpoo 12/10 15:17:56): the new title
  # kova_paramstree_1208 (janpoo 12/08 12:48:24 4 A): under the automatic turn signal 2 (its parent, the first setting value), then
  # the lane change 2; the value condition of before (optionRequires 1: the turn signal 2, fallback 0) is that dependency now
  # KOVA kova_lcsub_1210 (janpoo 12/10 15:17:56): under the lane change 2 now (its parent, the first setting value), then the turn signal 2
  assert [d.get("condition") or (d["setting"], d["equals"]) for d in setting["dependencies"]] == [
    "blindSpotMonitor", ("steering.lane_change_mode", 2), ("steering.auto_blinker", 2), "blinkerOutput", "adrvBlinkerHold"]  # KOVA kova_lcsub_1210
  assert "optionRequires" not in setting
  assert sc.parent_of(setting) == "steering.lane_change_mode"  # KOVA kova_lcsub_1210
  keys = [s["key"] for s in catalog["settings"]]
  assert keys.index(KEY) == keys.index("steering.lane_change_mode") + 1  # kova_frontcell_1209: the lane camera between is gone
  # the KovaLink row is off at the off value and active at 1
  row = {**setting, "availability": "available", "applyStatus": "available", "applyState": "applied",
         "dependencies": [{**d, "state": "met"} for d in setting["dependencies"]]}
  assert runtime_states.row_state({**row, "value": 0, "appliedValue": 0}) == "off"
  assert runtime_states.row_state({**row, "value": 1, "appliedValue": 1}) == "active"
  # on only with the lane change 2, the automatic turn signal 2, the blind-spot monitor and turn signal output
  met = dict.fromkeys((c["id"] for c in catalog["conditions"]), sc.MET)
  for lcm, ab, value, bsm, out in itertools.product((0, 1, 2), (0, 1, 2), (0, 1), (sc.MET, sc.UNSUPPORTED), (sc.MET, sc.UNSUPPORTED)):
    values = {"steering.lane_change_mode": lcm, "steering.auto_blinker": ab, KEY: value}
    effective = sc.effective_values(catalog, values, {**met, "blindSpotMonitor": bsm, "blinkerOutput": out})[KEY]
    assert effective == (1 if (lcm, ab, value, bsm, out) == (2, 2, 1, sc.MET, sc.MET) else 0), (values, bsm, out)
  # the car takes the same judgement
  for lcm, ab, value, spas, bsm in itertools.product((1, 2), (1, 2), (0, 1), (True, False), (True, False)):
    values = {"steering.lane_change_mode": lcm, "steering.auto_blinker": ab, KEY: value}
    assert running_one_touch_hold(FakeParams(values), capnp_cp(spas, bsm)) == ((lcm, ab, value, spas, bsm) == (2, 2, 1, True, True))
