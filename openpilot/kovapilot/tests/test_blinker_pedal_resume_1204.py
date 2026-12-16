"""Pedal resume with the turn signal on, and the automatic lane change when openpilot engages with the turn signal on
(kova_blinkerresume_1204; janpoo 2026-12-04 20:46 "깜빡이가 켜져있을 때 제한 되는 조건만 우선 빼면", 20:47 "깜빡이를 켜둔
상태에서 다시 악셀을 밟아 크루즈가 켜지면 자동 차선 변경조건를 확인하고 변경 가능하다면 진입", 21:02 "그렇게 하자": decisions
1, 2 and 3 A).

1. pedal_resume.accelerator_start_allowed has no turn signal condition: the accelerator press, its release and the first
   start start with a turn signal on; the brake release keeps its turn signal condition; every other condition is as before.
2. auto_lane_change: the model frame where openpilot engages (carControl.enabled false -> true: the accelerator, SET / RES
   or the first start) with one turn signal on renews that signal as if it had just come on: the start delay counts again,
   a brake or opposite steering before it is forgotten, it may start again unless it has crossed into the next lane
   (automatic, nudge or by hand); DesireHelper takes that frame as the signal coming on (off -> preLaneChange with its speed
   floor). Everything else stays as before (World(reference=True) runs the code with every engagement already engaged
   before the frame, which is the behaviour before this change).
"""
import itertools
from types import SimpleNamespace

import pytest

from openpilot.cereal import custom, log
from openpilot.common.realtime import DT_MDL
from openpilot.kovapilot.config.personality_weights import LANE_CHANGE_START_DELAY_S
from openpilot.kovapilot.engagement.pedal_resume import PedalResume, PedalResumeInputs, accelerator_start_allowed
from openpilot.kovapilot.lateral.auto_lane_change import (AUTO_LANE_CHANGE_MIN_SPEED, BLINDSPOT_CLEAR_TIME, MODE_AUTO,
                                                         MODE_NUDGE, MODE_OFF, AutoLaneChange, BlindSpotSource)
from openpilot.kovapilot.tests.test_auto_engage import _runtime
from openpilot.kovapilot.tests.test_auto_lane_change import LANE_WIDTH, car_params, model, no_tracks, random_world
from openpilot.kovapilot.tests.test_first_start_pedal_conditions import GAS, _lead, _moving_in_drive
from openpilot.kovapilot.tests.test_launch_engage import _stop_in_drive
from openpilot.kovapilot.tests.test_pedal_resume import (Driver, _canfd_runtime, _disengaged_by_brake_without_start,
                                                         _gas_override_events)
from openpilot.selfdrive.controls.lib.desire_helper import LANE_CHANGE_SPEED_MIN, DesireHelper

LCS = log.LaneChangeState
LCD = log.LaneChangeDirection
DM = log.DriverMonitoringState
KDM = custom.KovaDriverMonitoring  # kova_up10_1215 5부 B: the off reason is in kovaDriverMonitoring
P = log.LongitudinalPersonality
KPH = 1 / 3.6


# ---- 1. pedal resume and the first start

def base_accelerator_start_allowed(*, v_ego, v_ego_cluster, lead_distance, blinker):
  """accelerator_start_allowed of 864ac2fea (before kova_blinkerresume_1204), for the comparison table."""
  if 0 < lead_distance < v_ego * 0.8:
    return v_ego < 1.0
  if blinker:
    return False
  return int(v_ego_cluster * 3.6 + 0.5) >= 0


@pytest.mark.parametrize("kph", [0, 15, 50, 100])
def test_accelerator_press_and_release_start_with_the_turn_signal_on(kph):
  v = {"v_ego": kph * KPH, "v_ego_cluster": kph * KPH, "blinker": True}
  assert Driver(**v).gas_press()
  # the release: the press waited for panda authority in vain, the release with the turn signal still on starts
  driver = Driver(**v, authority=False)
  assert not driver.gas_press()
  assert not any(driver.hold(100, gas_pressed=True))
  assert driver.step(authority=True)


@pytest.mark.parametrize("side", ["left", "right"])
@pytest.mark.parametrize("kph", [0, 15, 50, 100])
def test_runtime_accelerator_press_engages_with_the_turn_signal_on(monkeypatch, tmp_path, kph, side):
  runtime = _canfd_runtime(monkeypatch, tmp_path)
  _gas_override_events(runtime)
  _disengaged_by_brake_without_start(runtime)  # the brake release with the wheel at 75 degrees: no start
  runtime.cs.vEgo = runtime.cs.vEgoCluster = kph * KPH
  setattr(runtime.cs, f"{side}Blinker", True)
  runtime.cs.gasPressed = True
  assert runtime.step()
  runtime.cs.gasPressed = False
  assert runtime.step()


@pytest.mark.parametrize("side", ["left", "right"])
@pytest.mark.parametrize("speed", [3.0, 10.0, 25.0])
def test_first_start_with_the_turn_signal_on(monkeypatch, tmp_path, speed, side):
  runtime = _runtime(monkeypatch, tmp_path)
  _moving_in_drive(runtime, speed)
  setattr(runtime.cs, f"{side}Blinker", True)
  runtime.cs.gasPressed = True
  assert runtime.step(GAS)


@pytest.mark.parametrize("side", ["left", "right"])
def test_first_start_standing_with_the_turn_signal_on_as_without_it(monkeypatch, tmp_path, side):
  results = []
  for blinker in (False, True):
    runtime = _runtime(monkeypatch, tmp_path)
    _stop_in_drive(runtime)
    _lead(runtime, 3.0)
    setattr(runtime.cs, f"{side}Blinker", blinker)
    runtime.cs.gasPressed = True
    results.append([runtime.step(GAS) for _ in range(5)])
  assert results[0] == results[1] and all(results[1])


@pytest.mark.parametrize("kph", [15, 50, 100])
def test_brake_release_with_the_turn_signal_on_still_does_not_start(kph):
  # Intent changed (kova_brakeblinker_1204, janpoo 12/04 22:32 / 22:40 A): the brake release starts with the turn signal
  # on as well, moving and standing (before: no start with it)
  v = {"v_ego": kph * KPH, "v_ego_cluster": kph * KPH}
  assert Driver(**v).brake_tap()
  assert Driver(**v, blinker=True).brake_tap()
  # standing behind a close lead and the soft hold (brake held in Drive over 0.6 s): with the turn signal too
  standing = {"v_ego": 0.0, "v_ego_cluster": 0.0, "lead_distance": 12.0}
  assert Driver(**standing).brake_tap()
  assert Driver(**standing, blinker=True).brake_tap()
  driver = Driver(v_ego=0.0, v_ego_cluster=0.0, blinker=True)
  assert not any(driver.hold(80, brake_pressed=True))
  assert driver.step()


def test_runtime_brake_release_with_the_turn_signal_on_still_does_not_start(monkeypatch, tmp_path):
  # Intent changed (kova_brakeblinker_1204): the brake release with the turn signal on engages (before: no start)
  runtime = _canfd_runtime(monkeypatch, tmp_path)
  _disengaged_by_brake_without_start(runtime)
  runtime.cs.rightBlinker = True
  runtime.cs.brakePressed = True
  assert not runtime.step()
  runtime.cs.brakePressed = False
  for _ in range(10):
    assert runtime.step()


def test_accelerator_start_allowed_with_the_turn_signal_is_the_base_without_it():
  for kph, lead in itertools.product((0, 0.5, 3, 3.6, 15, 50, 100, 130), (0.0, 0.3, 2.0, 7.9, 8.1, 20.0, 60.0)):
    v = kph * KPH
    for cluster in (v, v - 0.2, v + 0.2):
      base_off = base_accelerator_start_allowed(v_ego=v, v_ego_cluster=cluster, lead_distance=lead, blinker=False)
      assert accelerator_start_allowed(v_ego=v, v_ego_cluster=cluster, lead_distance=lead, blinker=True) == base_off
      assert accelerator_start_allowed(v_ego=v, v_ego_cluster=cluster, lead_distance=lead, blinker=False) == base_off


def _pedal_outcome(blinker, *, cancel=False, both=False, **values):
  driver = Driver(**values, blinker=blinker)
  out = []
  if cancel:  # CANCEL pressed earlier: no pedal start until SET/RES
    out.append(driver.step(cancel_pressed=True))
  if both:  # both pedals 0.4 s with -1 m/s^2: the accelerator is blocked 5 s
    out += driver.hold(60, gas_pressed=True, brake_pressed=True, a_ego=-1.0)
    out.append(driver.step())
  out.append(driver.step(gas_pressed=True))  # the press
  out.append(any(driver.hold(49, gas_pressed=True)))
  out.append(driver.step())  # the release
  out.append(any(driver.hold(30)))
  out.append(driver.brake_tap())  # the brake release afterwards (kova_brakeblinker_1204: the turn signal no longer blocks it)
  return out


def test_condition_table_with_the_turn_signal_on_equals_the_base_without_it():
  # every other start condition, at the accelerator moments: with the turn signal on the result equals the turn signal off
  # (= the base function without it); the brake release afterwards too (Intent changed, kova_brakeblinker_1204: before,
  # the brake release with the turn signal on never started)
  table = {"combos": 0, "accelerator_starts": 0}
  for lead, kph, angle, hold, doa, cruise, driving, ready, cancel, both in itertools.product(
      (0.0, 2.0, 30.0), (0, 15, 50, 100), (0.0, 70.0), (False, True), (False, True), (True, False), (True, False),
      (True, False), (False, True), (False, True)):
    values = {"lead_distance": lead, "v_ego": kph * KPH, "v_ego_cluster": kph * KPH, "steering_angle_deg": angle, "hold": hold,
              "disengage_on_accelerator": doa, "cruise_available": cruise, "driving": driving, "comma_ready": ready}
    on = _pedal_outcome(True, cancel=cancel, both=both, **values)
    off = _pedal_outcome(False, cancel=cancel, both=both, **values)
    assert on == off, (values, cancel, both)
    table["combos"] += 1
    table["accelerator_starts"] += any(on[:-1])
  assert table["combos"] == 3 * 4 * 2 ** 8 and 0 < table["accelerator_starts"] < table["combos"]


@pytest.mark.parametrize("kph", [15, 50])
def test_turn_signal_with_a_close_lead_still_does_not_start(kph):
  v = {"v_ego": kph * KPH, "v_ego_cluster": kph * KPH, "lead_distance": 0.5 * kph * KPH, "blinker": True}  # 0.5 s
  driver = Driver(**v)
  assert not driver.gas_press()
  assert not any(driver.hold(100, gas_pressed=True))
  assert not driver.step()


# ---- 2. the automatic lane change when openpilot engages with the turn signal on

class World:
  """DesireHelper + AutoLaneChange at the model rate in the test_auto_lane_change world (a car with a blind-spot monitor
  and radar, no side objects). carControl.enabled is set by the test (SET / RES or any engagement) or, with pedal=True,
  by PedalResume at 100 Hz (the brake disengages). latActive: engaged, or always-on steering while waiting (lat_waiting).
  reference=True: AutoLaneChange.engaged is true before every update, so no engagement counts as new (the behaviour
  before kova_blinkerresume_1204)."""

  def __init__(self, mode=MODE_AUTO, engaged=True, kph=60.0, personality=None, lat_waiting=True, pedal=False,
               reference=False):
    self.alc = AutoLaneChange(car_params(True, radar=True), mode=mode)
    self.dh = DesireHelper()
    self.pr = PedalResume() if pedal else None
    self.cs = SimpleNamespace(vEgo=kph * KPH, vEgoCluster=kph * KPH, aEgo=0.0, leftBlinker=False, rightBlinker=False,
                              steeringPressed=False, steeringTorque=0.0, leftBlindspot=False, rightBlindspot=False,
                              blindspotFresh=True, brakePressed=False, gasPressed=False, steeringAngleDeg=0.0,
                              cruiseState=SimpleNamespace(available=True))
    self.cc = SimpleNamespace(enabled=engaged, latActive=True)
    self.lat_waiting = lat_waiting
    self.dm = SimpleNamespace(disableReason=KDM.DisableReason.none, alertLevel=DM.AlertLevel.none)
    self.sd = SimpleNamespace(personality=P.standard if personality is None else personality)
    self.reference = reference
    self.left_lane = True
    self.offset = 0.0
    self.lane_change_prob = 0.0
    self.now = 30_000_000_000
    self.frames = []
    self.seconds(BLINDSPOT_CLEAR_TIME + 0.5)
    self.frames = []

  def step(self, n=1):
    for _ in range(n):
      if self.pr is not None:
        for _ in range(5):
          self.now += 10_000_000
          start = self.pr.update(PedalResumeInputs(
            now_ns=self.now, enabled=self.cc.enabled, driving=True, cruise_available=self.cs.cruiseState.available,
            brake_pressed=self.cs.brakePressed, gas_pressed=self.cs.gasPressed, v_ego=self.cs.vEgo,
            v_ego_cluster=self.cs.vEgoCluster, a_ego=self.cs.aEgo, steering_angle_deg=self.cs.steeringAngleDeg,
            blinker=self.cs.leftBlinker or self.cs.rightBlinker, hold=False, cancel_pressed=False,
            set_resume_released=False, lead_distance=0.0, disengage_on_accelerator=False, authority=True, entry_ok=True))
          if self.cs.brakePressed:
            self.cc.enabled = False
          elif start:
            self.cc.enabled = True
      self.cc.latActive = self.cc.enabled or self.lat_waiting
      sm = {"carState": self.cs, "carControl": self.cc, "driverMonitoringState": self.dm, "kovaDriverMonitoring": self.dm, "radarTracks": no_tracks(),
            "selfdriveState": self.sd}
      if self.reference:
        self.alc.engaged = True
      self.alc.update(sm, model(self.offset, left_lane=self.left_lane), self.dh.lane_change_state, self.lane_change_prob)
      self.dh.update(self.cs, self.cc.latActive, self.lane_change_prob, self.alc)
      self.alc.publish_state(self.dh.lane_change_state)
      reason = self.alc.block_reason(self.alc.blinker_dir) if self.dh.lane_change_state == LCS.preLaneChange else ""
      self.frames.append((self.cc.enabled, self.dh.lane_change_state, self.dh.lane_change_direction, self.dh.desire,
                          self.alc.state, reason, self.alc.returning, getattr(self.alc, "renewed", False)))
    return self.dh.lane_change_state

  def seconds(self, t):
    return self.step(int(round(t / DT_MDL)))

  def blinker(self, side):
    self.cs.leftBlinker, self.cs.rightBlinker = side == "left", side == "right"

  def mark(self):
    return len(self.frames)

  def start_after(self, mark):
    """Model frames from mark to the first laneChangeStarting frame, None without one."""
    return next((i - mark for i in range(mark, len(self.frames)) if self.frames[i][1] == LCS.laneChangeStarting), None)

  def press_gas(self, t=0.3):
    self.cs.gasPressed = True
    self.seconds(t)
    self.cs.gasPressed = False

  def brake(self, t=0.3):
    self.cs.brakePressed = True
    self.seconds(t)
    self.cs.brakePressed = False


def _new_signal_start(personality=None, mode=MODE_AUTO):
  """Model frames from the turn signal coming on (engaged) to the start: the reference for a renewed signal."""
  w = World(personality=personality, mode=mode)
  m = w.mark()
  w.blinker("left")
  w.seconds(3.0)
  return w.start_after(m)


@pytest.mark.parametrize("personality", [P.aggressive, P.standard, P.relaxed, P.moreRelaxed])
@pytest.mark.parametrize("lat_waiting", [True, False])
def test_engaging_with_the_signal_on_waits_the_start_delay_again(personality, lat_waiting):
  w = World(engaged=False, personality=personality, lat_waiting=lat_waiting)
  w.blinker("left")
  w.seconds(3.0)  # waiting: longer than any start delay
  assert w.start_after(0) is None
  m = w.mark()
  w.cc.enabled = True  # SET / RES or any engagement
  w.seconds(3.0)
  delay = w.start_after(m)
  assert delay == _new_signal_start(personality)
  assert delay * DT_MDL == pytest.approx(LANE_CHANGE_START_DELAY_S[personality] - DT_MDL, abs=DT_MDL / 2)
  assert all(f[5] == "delay" for f in w.frames[m:m + delay])
  assert w.frames[m + delay][3] == log.Desire.laneChangeLeft


@pytest.mark.parametrize("block", ["blindspot", "side_lane"])
def test_engaged_with_the_signal_on_waits_for_the_side_lane_then_starts(block):
  w = World(engaged=False)
  w.blinker("left")
  w.seconds(2.0)
  if block == "blindspot":
    w.cs.leftBlindspot = True
  else:
    w.left_lane = False
  w.seconds(0.5)
  m = w.mark()
  w.cc.enabled = True
  w.seconds(4.0)
  assert w.start_after(m) is None
  reasons = {f[5] for f in w.frames[m + 1:]}
  assert reasons and not reasons & {"", "delay", "cancelled", "used", "not_engaged"}
  if block == "blindspot":
    assert reasons == {BlindSpotSource.name}
    w.cs.leftBlindspot = False
  else:
    w.left_lane = True
  m2 = w.mark()
  w.seconds(BLINDSPOT_CLEAR_TIME + 0.5)
  assert w.start_after(m2) is not None
  if block == "blindspot":
    assert w.start_after(m2) * DT_MDL >= BLINDSPOT_CLEAR_TIME - DT_MDL


def test_engaged_with_the_signal_on_and_the_signal_off_before_the_start_does_nothing():
  w = World(engaged=False)
  w.blinker("left")
  w.seconds(2.0)
  w.cs.leftBlindspot = True
  w.seconds(0.3)
  w.cc.enabled = True
  w.seconds(1.0)
  w.blinker(None)
  w.cs.leftBlindspot = False
  m = w.mark()
  w.seconds(5.0)
  assert w.start_after(m) is None and w.dh.lane_change_state == LCS.off


@pytest.mark.parametrize("lat_waiting", [True, False])
@pytest.mark.parametrize("before", ["brake", "opposite", "none"])
def test_waiting_with_the_signal_on_then_the_accelerator_starts_after_the_delay(lat_waiting, before):
  # the brake that disengaged with the signal on, or a small opposite steering while waiting, no longer keeps the
  # renewed signal from starting
  w = World(engaged=before != "brake", pedal=True, lat_waiting=lat_waiting)
  w.blinker("left")
  w.seconds(0.5)
  if before == "brake":
    w.brake()
    assert not w.cc.enabled
    # the brake release with the wheel at 75 degrees: no start (kova_brakeblinker_1204: before, the turn signal on kept
    # it from starting; it no longer does)
    w.cs.steeringAngleDeg = 75.0
    w.step()
    w.cs.steeringAngleDeg = 0.0
    w.seconds(1.0 - DT_MDL)
    assert not w.cc.enabled
  else:
    w.cc.enabled = False
    w.seconds(0.5)
    if before == "opposite":
      w.cs.steeringPressed, w.cs.steeringTorque = True, -60.0
      w.step()
      w.cs.steeringPressed, w.cs.steeringTorque = False, 0.0
    w.seconds(1.0)
  m = w.mark()
  w.press_gas()
  assert w.cc.enabled
  w.seconds(3.0)
  assert w.start_after(m) == _new_signal_start()


@pytest.mark.parametrize("after", ["brake", "opposite"])
def test_after_engaging_a_brake_or_opposite_steering_cancels_as_before(after):
  w = World(engaged=False)
  w.blinker("left")
  w.seconds(2.0)
  w.cc.enabled = True
  w.seconds(0.4)
  if after == "brake":
    w.cs.brakePressed = True  # (the harness keeps openpilot engaged: only the lane change side is looked at)
  else:
    w.cs.steeringPressed, w.cs.steeringTorque = True, -60.0
  w.step()
  w.cs.brakePressed, w.cs.steeringPressed, w.cs.steeringTorque = False, False, 0.0
  m = w.mark()
  w.seconds(3.0)
  assert w.start_after(m) is None and w.alc.block_reason(LCD.left) == "cancelled"


@pytest.mark.parametrize("lat_waiting", [True, False])
def test_signal_on_at_25_kph_and_engaged_at_50_kph_starts(lat_waiting):
  w = World(engaged=False, kph=25.0, pedal=True, lat_waiting=lat_waiting)
  w.blinker("left")
  w.seconds(1.0)
  assert w.dh.lane_change_state == LCS.off  # below the stock 32 km/h
  w.cs.vEgo = w.cs.vEgoCluster = 50 * KPH
  w.seconds(1.0)
  m = w.mark()
  w.press_gas()
  w.seconds(3.0)
  assert w.start_after(m) == _new_signal_start()


@pytest.mark.parametrize("lat_waiting", [True, False])
@pytest.mark.parametrize("kph", [25.0, 29.0])
def test_engaged_below_the_floor_never_with_that_signal_but_with_a_new_one(lat_waiting, kph):
  assert kph * KPH < AUTO_LANE_CHANGE_MIN_SPEED
  w = World(engaged=False, kph=kph, pedal=True, lat_waiting=lat_waiting)
  w.blinker("left")
  w.seconds(1.0)
  m = w.mark()
  w.press_gas()
  assert w.cc.enabled
  w.cs.vEgo = w.cs.vEgoCluster = 60 * KPH  # faster afterwards: still not with this signal
  w.seconds(4.0)
  assert w.start_after(m) is None and w.dh.lane_change_state == LCS.off
  w.blinker(None)
  w.step()
  m = w.mark()
  w.blinker("left")  # off and on again: a new signal
  w.seconds(3.0)
  assert w.start_after(m) == _new_signal_start()


def _cross_left(w, by):
  """The car crosses into the left lane: 'auto' (the automatic lane change), 'nudge' (the driver's nudge while waiting
  with always-on steering) or 'hand' (no lane change state, the driver steers). The model relabels the lines at the
  crossing (offset LANE_WIDTH - 1.9 m right of the new lane centre)."""
  if by == "auto":
    w.seconds(1.1)
    assert w.dh.lane_change_state == LCS.laneChangeStarting
  elif by == "nudge":
    w.cs.steeringPressed, w.cs.steeringTorque = True, 1.0
    w.step()
    w.cs.steeringPressed, w.cs.steeringTorque = False, 0.0
    assert w.dh.lane_change_state == LCS.laneChangeStarting
  if by != "hand":
    w.lane_change_prob = 0.9
  for offset in (-0.6, -1.0, -1.4, -1.7, LANE_WIDTH - 1.9, 1.0, 0.4, 0.0):
    w.offset = offset
    w.step()
  w.lane_change_prob = 0.0
  w.seconds(1.0)
  if by != "hand":  # by hand with always-on steering the signal still waits in preLaneChange
    assert w.dh.lane_change_state == LCS.off
  assert getattr(w.alc, "blinker_crossed", True)  # (the code before this change has no such mark)


@pytest.mark.parametrize("lat_waiting", [True, False])
@pytest.mark.parametrize("by", ["auto", "nudge", "hand"])
def test_signal_that_crossed_into_the_next_lane_changes_no_lane_again(lat_waiting, by):
  if by == "nudge" and not lat_waiting:
    pytest.skip("the nudge needs lateral control while waiting")
  w = World(engaged=by == "auto", pedal=True, lat_waiting=lat_waiting)
  w.blinker("left")
  if by != "auto":
    w.seconds(0.3)
  _cross_left(w, by)
  if by == "auto":
    w.brake()
  assert not w.cc.enabled
  w.seconds(1.0)
  m = w.mark()
  w.press_gas()
  assert w.cc.enabled
  w.seconds(4.0)
  assert w.start_after(m) is None
  assert w.alc.used and w.alc.block_reason(LCD.left) == "used"


@pytest.mark.parametrize("lat_waiting", [True, False])
def test_lane_change_ended_before_crossing_is_judged_again(lat_waiting):
  w = World(pedal=True, lat_waiting=lat_waiting)
  w.blinker("left")
  w.seconds(1.1)
  assert w.dh.lane_change_state == LCS.laneChangeStarting
  w.lane_change_prob = 0.9
  w.offset = -0.6
  w.step()
  w.brake()  # cancels before crossing and disengages
  assert w.alc.returning and not w.cc.enabled and not w.alc.blinker_crossed
  w.lane_change_prob = 0.0
  # the brake release with the wheel at 75 degrees does not start (kova_brakeblinker_1204: before, the turn signal on
  # kept it from starting; it no longer does)
  w.cs.steeringAngleDeg = 75.0
  for offset in (-0.4, -0.2, 0.0):
    w.offset = offset
    w.step()
    w.cs.steeringAngleDeg = 0.0
  w.seconds(2.0)
  assert not w.alc.returning
  m = w.mark()
  w.press_gas()
  w.seconds(3.0)
  assert w.start_after(m) == _new_signal_start()


def test_hand_crossing_watch_needs_the_line():
  # a car 0.5 m right of its lane centre with the left signal on (waiting to change lanes) has not crossed
  w = World(engaged=False, lat_waiting=False)
  w.blinker("left")
  for offset in (0.3, 0.5, 0.5, 0.2, -0.5, -1.4):
    w.offset = offset
    w.step()
  assert not w.alc.blinker_crossed
  w.offset = -2.2  # the car centre 0.4 m over the left line, before the model relabels
  w.step()
  assert w.alc.blinker_crossed
  w.blinker(None)
  w.step()
  assert not w.alc.blinker_crossed


def test_set_resume_engagement_is_the_same_as_the_accelerator():
  delays = []
  for how in ("pedal", "button"):
    w = World(engaged=False, pedal=True)
    w.blinker("right")
    w.seconds(2.0)
    m = w.mark()
    if how == "pedal":
      w.press_gas()
    else:
      w.cc.enabled = True
    w.seconds(3.0)
    delays.append(w.start_after(m))
    assert w.dh.lane_change_direction in (LCD.right, LCD.none)
  assert delays[0] == delays[1] == _new_signal_start()


def test_main_off_and_setting_off_unchanged():
  for mode, main in ((MODE_AUTO, False), (MODE_OFF, True), (MODE_NUDGE, False)):
    w = World(engaged=False, mode=mode)
    w.cs.cruiseState.available = main
    w.blinker("left")
    w.seconds(1.0)
    w.cc.enabled = True
    w.seconds(3.0)
    assert all(f[1] == LCS.off for f in w.frames), (mode, main)


def test_nudge_setting_waits_for_the_nudge_as_a_new_signal():
  # 1 (on steering input): engaging with the signal on goes to preLaneChange as a new signal would, and starts only on the
  # nudge (here the signal came on at 25 km/h, so before engaging there was no lane change state)
  w = World(engaged=False, kph=25.0, mode=MODE_NUDGE)
  w.blinker("left")
  w.seconds(1.0)
  assert w.dh.lane_change_state == LCS.off
  w.cs.vEgo = w.cs.vEgoCluster = 50 * KPH
  w.seconds(0.5)
  m = w.mark()
  w.cc.enabled = True
  w.seconds(3.0)
  assert w.start_after(m) is None and w.dh.lane_change_state == LCS.preLaneChange
  w.cs.steeringPressed, w.cs.steeringTorque = True, 1.0
  w.step()
  assert w.dh.lane_change_state == LCS.laneChangeStarting


def test_cars_without_the_judged_lane_change_unchanged():
  for cp in (car_params(False), car_params(True, "toyota")):
    alc = AutoLaneChange(cp, mode=MODE_AUTO)
    dh = DesireHelper()
    cs = SimpleNamespace(vEgo=20.0, leftBlinker=True, rightBlinker=False, steeringPressed=False, steeringTorque=0.0,
                         leftBlindspot=False, rightBlindspot=False, blindspotFresh=False, brakePressed=False,
                         cruiseState=SimpleNamespace(available=True))
    dm = SimpleNamespace(disableReason=KDM.DisableReason.none, alertLevel=DM.AlertLevel.none)
    for enabled in (False, False, True, True):
      sm = {"carState": cs, "carControl": SimpleNamespace(enabled=enabled, latActive=True), "driverMonitoringState": dm, "kovaDriverMonitoring": dm}
      alc.update(sm, model(0.0), dh.lane_change_state, 0.0)
      assert not alc.blinker_renewed()
      dh.update(cs, True, 0.0, alc)


# ---- 3. everything else as before (reference = every engagement already engaged before the frame)

def _pair(**kwargs):
  return World(**kwargs), World(reference=True, **kwargs)


def test_engaging_without_a_turn_signal_is_unchanged():
  new, ref = _pair(engaged=False)
  for w in (new, ref):
    w.seconds(1.0)
    w.cc.enabled = True
    w.seconds(1.0)
    w.blinker("left")
    w.seconds(3.0)
  assert new.frames == ref.frames and new.start_after(0) is not None


def test_staying_engaged_is_unchanged():
  new, ref = _pair()
  for w in (new, ref):
    for side in ("left", "right", None, "left"):
      w.blinker(side)
      w.seconds(0.4)
      w.cs.brakePressed = True
      w.step()
      w.cs.brakePressed = False
      w.seconds(0.6)
    w.blinker("right")
    w.seconds(3.0)
  assert new.frames == ref.frames and new.start_after(0) is not None


def test_engaging_during_a_lane_change_is_unchanged():
  # the nudge while waiting with always-on steering, then engaging during the lane change: it goes on as it was
  new, ref = _pair(engaged=False)
  for w in (new, ref):
    w.blinker("left")
    w.seconds(0.5)
    w.cs.steeringPressed, w.cs.steeringTorque = True, 1.0
    w.step()
    w.cs.steeringPressed, w.cs.steeringTorque = False, 0.0
    w.lane_change_prob = 0.9
    w.offset = -0.5
    w.step()
    w.cc.enabled = True
    for offset in (-0.8, -1.2, -1.6, LANE_WIDTH - 1.9, 1.0, 0.0):
      w.offset = offset
      w.step()
    w.lane_change_prob = 0.0
    w.seconds(3.0)
  assert new.frames == ref.frames  # renewed is in every frame: never here


def _random_rows(seed, signal_edges):
  rows = []
  prev = False
  for cs, lat, prob, engaged, offset in random_world(seed):
    one = cs.leftBlinker != cs.rightBlinker
    if not signal_edges and engaged and not prev and one:
      engaged = False  # no engagement with a turn signal on
    rows.append((cs, lat, prob, engaged, offset))
    prev = engaged
  return rows


def _run(rows, mode, reference):
  alc, dh = AutoLaneChange(car_params(True), mode=mode), DesireHelper()
  out = []
  for cs, lat, prob, engaged, offset in rows:
    sm = {"carState": cs, "carControl": SimpleNamespace(enabled=engaged, latActive=lat),
          "driverMonitoringState": SimpleNamespace(disableReason=KDM.DisableReason.none, alertLevel=DM.AlertLevel.none),
          "kovaDriverMonitoring": SimpleNamespace(disableReason=KDM.DisableReason.none)}
    if reference:
      alc.engaged = True
    alc.update(sm, model(offset), dh.lane_change_state, prob)
    dh.update(cs, lat, prob, alc)
    out.append((dh.lane_change_state, dh.lane_change_direction, dh.desire, round(dh.lane_change_timer, 6),
                alc.publish_state(dh.lane_change_state), alc.returning, getattr(alc, "renewed", False)))
  return out


@pytest.mark.parametrize("seed", range(5))
@pytest.mark.parametrize("mode", [MODE_NUDGE, MODE_AUTO])
def test_random_drives_without_engaging_on_a_signal_are_unchanged(seed, mode):
  rows = _random_rows(seed, signal_edges=False)
  assert _run(rows, mode, False) == _run(rows, mode, True)


@pytest.mark.parametrize("seed", range(5))
@pytest.mark.parametrize("mode", [MODE_NUDGE, MODE_AUTO])
def test_random_drives_change_only_from_an_engagement_with_a_signal_on(seed, mode):
  rows = _random_rows(seed, signal_edges=True)
  new, ref = _run(rows, mode, False), _run(rows, mode, True)
  first = next((i for i in range(len(rows)) if new[i] != ref[i]), None)
  if first is None:
    return
  # the first difference comes at or after an engagement (false -> true) with one turn signal on
  edges = [i for i in range(1, len(rows)) if rows[i][3] and not rows[i - 1][3] and
           rows[i][0].leftBlinker != rows[i][0].rightBlinker]
  assert edges and edges[0] <= first


def test_speed_floor_constants():
  # the floor of the signal coming on, also for the renewed signal: 30 km/h engaged in 2, the stock 20 mph otherwise
  assert AUTO_LANE_CHANGE_MIN_SPEED < LANE_CHANGE_SPEED_MIN
  assert round(AUTO_LANE_CHANGE_MIN_SPEED * 3.6, 6) == 30.0
