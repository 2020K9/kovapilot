"""Pedal resume at the brake release with the turn signal on (kova_brakeblinker_1204; janpoo 2026-12-04 22:32:52 "A 그리고
브레이크를 뗄 때도 깜빡이랑 상관없이 악셀과 동일하게 크루즈가 켜지는게 좋겠어", 22:40:02 "A 로 하자": standing still too).

pedal_resume no longer looks at the turn signal at the brake release: moving, and standing (the soft hold and the lead
within 20 m), the brake release starts with a turn signal on whenever it starts with it off. Every other condition, the set
speed after it and the standstill hold are as before. BasePedalResume below is the code before (cc24bbb6a: the brake
release only without a turn signal). The automatic lane change at that engagement is not changed: auto_lane_change renews
the signal on carControl.enabled false -> true (kova_blinkerresume_1204), so it judges it as for an accelerator
engagement at the same moment: the start delay, then the side lane checks; never below 30 km/h with that signal (also when
the car speeds up afterwards, or follows a lead that drives off after a standing start); never again once that signal has
crossed into the next lane.
"""
import dataclasses
import itertools
import random

import pytest
from opendbc.car.structs import car

from openpilot.cereal import log
from openpilot.common.constants import CV
from openpilot.common.realtime import DT_MDL
from openpilot.kovapilot.engagement.pedal_resume import (AUTHORITY_WAIT_NS, AUTO_GAS_TOK_SPEED_KPH, LOW_SPEED_LEAD_DISTANCE_M,
                                                         LOW_SPEED_STEERING_ANGLE_DEG, PedalResume, PedalResumeInputs,
                                                         accelerator_start_allowed)
from openpilot.kovapilot.lateral.auto_lane_change import AUTO_LANE_CHANGE_MIN_SPEED, BLINDSPOT_CLEAR_TIME, BlindSpotSource
from openpilot.kovapilot.longitudinal.resume_set_speed import ResumeSetSpeed, Start
from openpilot.kovapilot.longitudinal.standstill_hold import StandstillHold, hold_inputs
from openpilot.kovapilot.tests.test_auto_engage import _runtime
from openpilot.kovapilot.tests.test_auto_lane_change import model, no_tracks
from openpilot.kovapilot.tests.test_blinker_pedal_resume_1204 import World, _cross_left, _new_signal_start
from openpilot.kovapilot.tests.test_first_start_pedal_conditions import GAS, _lead, _moving_in_drive
from openpilot.kovapilot.tests.test_pedal_resume import _canfd_runtime, _disengaged_by_brake_without_start
from openpilot.selfdrive.car.cruise import V_CRUISE_INITIAL, VCruiseHelper

LCS = log.LaneChangeState
LCD = log.LaneChangeDirection
KPH = 1 / 3.6
FRAME_NS = 10_000_000
SETTLE_NS = 20_000_000_000


class BasePedalResume(PedalResume):
  """PedalResume of cc24bbb6a (before kova_brakeblinker_1204): _starts as it was, the brake release only without a turn
  signal."""

  @staticmethod
  def _starts(i, brake_released, accelerator, soft_hold=False):
    v_kph = int(i.v_ego_cluster * 3.6 + 0.5)
    if accelerator:
      if i.disengage_on_accelerator:
        return False
      return accelerator_start_allowed(v_ego=i.v_ego, v_ego_cluster=i.v_ego_cluster, lead_distance=i.lead_distance,
                                       blinker=i.blinker)
    if brake_released and not i.blinker:
      if v_kph > AUTO_GAS_TOK_SPEED_KPH:
        return True
      if soft_hold:
        return True
      return abs(i.steering_angle_deg) < LOW_SPEED_STEERING_ANGLE_DEG and 0 < i.lead_distance < LOW_SPEED_LEAD_DISTANCE_M
    return False


class Pedals:
  """test_pedal_resume.Driver with the policy class as an argument (PedalResume or BasePedalResume)."""

  def __init__(self, policy=PedalResume, **kwargs):
    self.policy = policy()
    self.now = 0
    self.values = {"enabled": False, "driving": True, "cruise_available": True, "brake_pressed": False, "gas_pressed": False,
                   "v_ego": 15.0, "v_ego_cluster": 15.0, "a_ego": 0.0, "steering_angle_deg": 0.0, "blinker": False,
                   "hold": False, "cancel_pressed": False, "set_resume_released": False, "lead_distance": 0.0,
                   "disengage_on_accelerator": False, "authority": True, "entry_ok": True}
    self.values.update(kwargs)
    self.step()
    self.now += SETTLE_NS

  def step(self, **kwargs):
    self.now += FRAME_NS
    return self.policy.update(PedalResumeInputs(now_ns=self.now, **{**self.values, **kwargs}))

  def hold(self, frames, **kwargs):
    return [self.step(**kwargs) for _ in range(frames)]

  def brake_release(self, frames=50, **kwargs):
    """The brake held `frames` x 10 ms, then released: did the release (or the 0.5 s after it) start?"""
    assert not any(self.hold(frames, brake_pressed=True, **kwargs))
    return any([self.step(**kwargs)] + self.hold(int(AUTHORITY_WAIT_NS / FRAME_NS), **kwargs))


# ---- (1) the brake release starts with the turn signal on

MOVING = [15, 50, 100]
STANDING = {"soft_hold": {"frames": 80, "lead_distance": 0.0},     # standing in Drive on the brake 0.8 s (> 0.6 s)
            "lead_20m": {"frames": 30, "lead_distance": 12.0}}     # 0.3 s, a lead 12 m ahead, the wheel straight


@pytest.mark.parametrize("kph", MOVING)
def test_brake_release_moving_starts_with_the_turn_signal_on(kph):
  v = {"v_ego": kph * KPH, "v_ego_cluster": kph * KPH}
  assert Pedals(**v, blinker=True).brake_release()
  assert Pedals(**v, blinker=False).brake_release()
  assert not Pedals(BasePedalResume, **v, blinker=True).brake_release()  # before


@pytest.mark.parametrize("path", sorted(STANDING))
def test_brake_release_standing_starts_with_the_turn_signal_on(path):
  # 0 km/h: the soft hold (the brake held over 0.6 s) and the lead within 20 m (the wheel under 20 degrees)
  p = STANDING[path]
  v = {"v_ego": 0.0, "v_ego_cluster": 0.0, "lead_distance": p["lead_distance"]}
  assert Pedals(**v, blinker=True).brake_release(p["frames"])
  assert Pedals(**v, blinker=False).brake_release(p["frames"])
  assert not Pedals(BasePedalResume, **v, blinker=True).brake_release(p["frames"])
  # standing without either (the brake held 0.3 s, no lead): no start, with the turn signal as without it
  short = {"v_ego": 0.0, "v_ego_cluster": 0.0}
  assert not Pedals(**short, blinker=True).brake_release(30)
  assert not Pedals(**short, blinker=False).brake_release(30)


def _runtime_after_brake(monkeypatch, tmp_path, kph):
  runtime = _canfd_runtime(monkeypatch, tmp_path)
  _disengaged_by_brake_without_start(runtime)
  runtime.cs.vEgo = runtime.cs.vEgoCluster = kph * KPH
  runtime.cs.standstill = kph == 0
  return runtime


@pytest.mark.parametrize("side", ["left", "right"])
@pytest.mark.parametrize("kph", MOVING)
def test_runtime_brake_release_moving_engages_with_the_turn_signal_on(monkeypatch, tmp_path, kph, side):
  runtime = _runtime_after_brake(monkeypatch, tmp_path, kph)
  setattr(runtime.cs, f"{side}Blinker", True)
  runtime.cs.brakePressed = True
  assert not runtime.step()
  runtime.cs.brakePressed = False
  assert runtime.step()


@pytest.mark.parametrize("side", ["left", "right"])
@pytest.mark.parametrize("path", sorted(STANDING))
def test_runtime_brake_release_standing_engages_with_the_turn_signal_on(monkeypatch, tmp_path, path, side):
  runtime = _runtime_after_brake(monkeypatch, tmp_path, 0)
  if path == "lead_20m":
    _lead(runtime, 12.0)
  setattr(runtime.cs, f"{side}Blinker", True)
  runtime.cs.brakePressed = True
  for _ in range(8 if path == "soft_hold" else 1):  # 100 ms steps: 0.8 s (soft hold) or 0.1 s
    assert not runtime.step()
  runtime.cs.brakePressed = False
  assert runtime.step()


# ---- (2) every other brake release condition: with the turn signal on as the base without it

def _brake_outcome(policy, blinker, *, cancel, both, long_brake, **values):
  p = Pedals(policy, **values, blinker=blinker)
  out = []
  if cancel in ("cancel", "cancel_set_resume"):  # CANCEL pressed: no pedal start until SET/RES
    out.append(p.step(cancel_pressed=True))
  if cancel == "cancel_set_resume":
    out.append(p.step(set_resume_released=True))
  if both:  # both pedals 0.6 s with -1 m/s^2: the next 5 s are blocked
    out += p.hold(60, gas_pressed=True, brake_pressed=True, a_ego=-1.0)
  out += p.hold(80 if long_brake else 30, brake_pressed=True)
  out.append(p.step())  # the release
  out += p.hold(60)  # the panda wait (0.5 s) and after
  return out


def test_brake_release_condition_table_with_the_turn_signal_on_equals_the_base_without_it():
  table = {"combos": 0, "starts": 0}
  for lead, kph, angle, hold, doa, cruise, driving, ready, cancel, both, long_brake in itertools.product(
      (0.0, 12.0, 25.0), (0, 50), (0.0, 25.0, 75.0), (False, True), (False, True), (True, False), (True, False),
      (True, False), ("none", "cancel", "cancel_set_resume"), (False, True), (False, True)):
    values = {"lead_distance": lead, "v_ego": kph * KPH, "v_ego_cluster": kph * KPH, "steering_angle_deg": angle,
              "hold": hold, "disengage_on_accelerator": doa, "cruise_available": cruise, "driving": driving,
              "comma_ready": ready}
    kw = {"cancel": cancel, "both": both, "long_brake": long_brake, **values}
    on = _brake_outcome(PedalResume, True, **kw)
    base_off = _brake_outcome(BasePedalResume, False, **kw)
    assert on == base_off, kw
    if cancel == "none" and not both:
      assert not any(_brake_outcome(BasePedalResume, True, **kw)), kw  # before: never with the turn signal on
    table["combos"] += 1
    table["starts"] += any(on)
  assert table["combos"] == 3 * 2 * 3 * 2 ** 7 * 3 and 0 < table["starts"] < table["combos"]


def test_brake_release_waits_for_panda_authority_and_entry_with_the_turn_signal_as_without_it():
  for authority, entry_ok in itertools.product((False, True), (False, True)):
    for kph in (0, 50):
      v = {"v_ego": kph * KPH, "v_ego_cluster": kph * KPH, "authority": authority, "entry_ok": entry_ok}
      frames = 80 if kph == 0 else 30
      assert Pedals(**v, blinker=True).brake_release(frames) == Pedals(BasePedalResume, **v).brake_release(frames) \
        == (authority and entry_ok)


# ---- (3) the set speed and the standstill hold after it: with the turn signal as without it

def _card(blinker):
  # card order (test_resume_set_speed.card_setup): update_v_cruise, then initialize_v_cruise and resume_set_speed on the
  # engaging step with the carState before it, then ResumeSetSpeed.update
  helper = VCruiseHelper(car.CarParams(pcmCruise=False, openpilotLongitudinalControl=True))
  resume = ResumeSetSpeed()
  state = {"enabled_prev": False, "cs_prev": car.CarState.new_message()}

  def step(kph, *, brake=False, enabled=True, buttons=()):
    CS = car.CarState.new_message(vEgo=kph * CV.KPH_TO_MS, vEgoCluster=kph * CV.KPH_TO_MS, brakePressed=brake,
                                  standstill=kph == 0, leftBlinker=blinker, cruiseState={"available": True},
                                  buttonEvents=[{"type": b, "pressed": p} for b, p in buttons])
    helper.update_v_cruise(CS, enabled, is_metric=True)
    if enabled and not state["enabled_prev"]:
      kept_kph = helper.v_cruise_kph_last
      helper.initialize_v_cruise(state["cs_prev"], V_CRUISE_INITIAL)
      resume.initialize(state["cs_prev"], helper, kept_kph=kept_kph, accelerator_alone=False, is_metric=True)
    resume.update(CS)
    state["enabled_prev"] = enabled
    state["cs_prev"] = CS
    return helper.v_cruise_kph, resume.last_start

  return step


def _set_speed_after_brake_release(release_kph, blinker):
  step = _card(blinker)
  step(60, enabled=False)
  step(60, enabled=False, buttons=[("decelCruise", True)])
  step(60, enabled=False, buttons=[("decelCruise", False)])
  out = [step(60) for _ in range(5)]  # engaged with SET at 60 km/h
  out += [step(release_kph, brake=True, enabled=False) for _ in range(21)]
  out.append(step(release_kph, enabled=False))  # the release
  out += [step(release_kph, enabled=False) for _ in range(30)]  # pedal resume waits up to 0.5 s for panda
  out += [step(release_kph) for _ in range(5)]  # engaged by the brake release
  return out


@pytest.mark.parametrize("release_kph", [0, 15, 50, 100])
def test_set_speed_after_the_brake_release_is_the_same_with_the_turn_signal(release_kph):
  on, off = _set_speed_after_brake_release(release_kph, True), _set_speed_after_brake_release(release_kph, False)
  assert on == off
  v_cruise, start = on[-1]
  if release_kph == 0:
    assert start == Start.BRAKE_STOPPED and v_cruise == 60  # the set speed of before
  else:
    assert start == Start.BRAKE_MOVING and v_cruise == release_kph  # the current speed


def _hold_run(blinker):
  hold = StandstillHold()
  out = []
  now = 0
  for frame in range(400):
    now += FRAME_NS
    brake = frame < 100  # standing on the brake 1 s, then released: engaged (soft hold) at frame 101
    enabled = frame > 100
    gas = frame >= 300  # the accelerator after 2 s
    CS = car.CarState.new_message(vEgo=0.0, aEgo=0.0, standstill=True, gearShifter="drive", brakePressed=brake,
                                  gasPressed=gas, leftBlinker=blinker, rightBlinker=False)
    CC = car.CarControl.new_message(enabled=enabled, longActive=enabled, orientationNED=[0.0, 0.0, 0.0],
                                    actuators={"accel": 0.0})
    i = hold_inputs(now, CS, CC, stopping=enabled, has_lead=False)
    out.append((i, hold.update(i)))
  return out


def test_standstill_hold_after_a_standing_brake_release_is_the_same_with_the_turn_signal():
  on, off = _hold_run(True), _hold_run(False)
  assert on == off
  assert any(h for _, h in on[101:300])  # the soft hold holds the standing car until the accelerator


# ---- (4)(5) the automatic lane change at the brake release engagement = an accelerator engagement at that moment

class BrakeWorld(World):
  """test_blinker_pedal_resume_1204.World with pedal resume always on, a lead distance (lead) as its input and base=True
  for the pedal resume before (BasePedalResume)."""

  def __init__(self, base=False, lead=0.0, **kwargs):
    self.lead = lead
    super().__init__(pedal=True, **kwargs)
    if base:
      self.pr = BasePedalResume()

  def step(self, n=1):
    for _ in range(n):
      for _ in range(5):
        self.now += 10_000_000
        start = self.pr.update(PedalResumeInputs(
          now_ns=self.now, enabled=self.cc.enabled, driving=True, cruise_available=self.cs.cruiseState.available,
          brake_pressed=self.cs.brakePressed, gas_pressed=self.cs.gasPressed, v_ego=self.cs.vEgo,
          v_ego_cluster=self.cs.vEgoCluster, a_ego=self.cs.aEgo, steering_angle_deg=self.cs.steeringAngleDeg,
          blinker=self.cs.leftBlinker or self.cs.rightBlinker, hold=False, cancel_pressed=False,
          set_resume_released=False, lead_distance=self.lead, disengage_on_accelerator=False, authority=True,
          entry_ok=True))
        if self.cs.brakePressed:
          self.cc.enabled = False
        elif start:
          self.cc.enabled = True
      self.cc.latActive = self.cc.enabled or self.lat_waiting
      sm = {"carState": self.cs, "carControl": self.cc, "driverMonitoringState": self.dm, "kovaDriverMonitoring": self.dm, "radarTracks": no_tracks(),
            "selfdriveState": self.sd}
      self.alc.update(sm, model(self.offset, left_lane=self.left_lane), self.dh.lane_change_state, self.lane_change_prob)
      self.dh.update(self.cs, self.cc.latActive, self.lane_change_prob, self.alc)
      self.alc.publish_state(self.dh.lane_change_state)
      reason = self.alc.block_reason(self.alc.blinker_dir) if self.dh.lane_change_state == LCS.preLaneChange else ""
      self.frames.append((self.cc.enabled, self.dh.lane_change_state, self.dh.lane_change_direction, self.dh.desire,
                          self.alc.state, reason, self.alc.returning, getattr(self.alc, "renewed", False)))
    return self.dh.lane_change_state


def _disengage_with_the_signal(kph=60.0, side="left", lat_waiting=True, base=False, lead=0.0, standing_brake=1.0):
  """Engaged, the turn signal on, the brake (disengages; auto_lane_change marks the signal cancelled), still on the
  brake; returns the world and the model frame of the release to come."""
  w = BrakeWorld(engaged=True, kph=kph, lat_waiting=lat_waiting, base=base, lead=lead)
  w.blinker(side)
  w.seconds(0.4)
  w.cs.brakePressed = True
  w.seconds(standing_brake)
  assert not w.cc.enabled
  return w


def _release(w, how):
  """The release frame: 'brake' (the brake release alone) or 'accelerator' (the accelerator pressed in that frame)."""
  m = w.mark()
  w.cs.brakePressed = False
  if how == "accelerator":
    w.cs.gasPressed = True
    w.step()
    w.cs.gasPressed = False
  else:
    w.step()
  return m


def _pair(scene, **kwargs):
  """The same scene engaged by the brake release and by the accelerator at that frame: (brake world, accelerator world,
  release frame)."""
  out = []
  for how in ("brake", "accelerator"):
    w = _disengage_with_the_signal(**kwargs)
    m = _release(w, how)
    assert w.cc.enabled, how
    scene(w)
    out.append(w)
  assert out[0].frames[m:] == out[1].frames[m:]
  return out[0], out[1], m


@pytest.mark.parametrize("lat_waiting", [True, False])
@pytest.mark.parametrize("side", ["left", "right"])
@pytest.mark.parametrize("kph", [50.0, 100.0])
def test_brake_release_engagement_starts_after_the_delay_like_the_accelerator(kph, side, lat_waiting):
  w, _, m = _pair(lambda w: w.seconds(3.0), kph=kph, side=side, lat_waiting=lat_waiting)
  assert w.frames[m][7]  # renewed: the signal judged as coming on (auto_lane_change, kova_blinkerresume_1204)
  delay = w.start_after(m)
  assert delay == _new_signal_start()
  assert all(f[5] == "delay" for f in w.frames[m:m + delay])
  assert w.frames[m + delay][3] == (log.Desire.laneChangeLeft if side == "left" else log.Desire.laneChangeRight)


def test_brake_release_engagement_waits_for_the_blind_spot_while_the_signal_stays_on():
  def scene(w):
    w.cs.leftBlindspot = True
    w.seconds(3.0)
    w.cs.leftBlindspot = False
    w.seconds(BLINDSPOT_CLEAR_TIME + 1.5)

  w, _, m = _pair(scene)
  waiting = w.frames[m + 1:m + int(3.0 / DT_MDL)]
  assert {f[5] for f in waiting} == {BlindSpotSource.name} and all(f[1] == LCS.preLaneChange for f in waiting)
  start = w.start_after(m)
  assert start is not None and start * DT_MDL >= 3.0 + BLINDSPOT_CLEAR_TIME - DT_MDL


def test_brake_release_engagement_and_the_signal_off_before_the_start_does_nothing():
  def scene(w):
    w.cs.leftBlindspot = True
    w.seconds(1.0)
    w.blinker(None)
    w.cs.leftBlindspot = False
    w.seconds(4.0)

  w, _, m = _pair(scene)
  assert w.start_after(m) is None and w.dh.lane_change_state == LCS.off


@pytest.mark.parametrize("lat_waiting", [True, False])
@pytest.mark.parametrize("kph", [15.0, 25.0, 29.0])
def test_brake_release_engagement_below_30_kph_never_with_that_signal(kph, lat_waiting):
  assert kph * KPH < AUTO_LANE_CHANGE_MIN_SPEED

  def scene(w):
    w.cs.vEgo = w.cs.vEgoCluster = 70 * KPH  # faster afterwards: still not with this signal
    w.seconds(4.0)

  w, _, m = _pair(scene, kph=kph, lat_waiting=lat_waiting)
  assert w.start_after(m) is None and all(f[1] == LCS.off for f in w.frames[m:])
  w.blinker(None)
  w.step()
  m2 = w.mark()
  w.blinker("left")  # off and on again: a new signal
  w.seconds(3.0)
  assert w.start_after(m2) == _new_signal_start()


def test_brake_release_engagement_after_the_signal_crossed_changes_no_lane_again():
  # engaged, the automatic lane change with this signal crosses into the next lane, the signal stays on, the brake, the
  # release: the signal crossed already (used), no new lane change with it
  out = []
  for how in ("brake", "accelerator"):
    w = BrakeWorld(engaged=True)
    w.blinker("left")
    _cross_left(w, "auto")
    assert w.alc.blinker_crossed
    w.cs.brakePressed = True
    w.seconds(0.5)
    assert not w.cc.enabled
    m = _release(w, how)
    assert w.cc.enabled
    w.seconds(4.0)
    assert w.start_after(m) is None and w.alc.used and w.alc.block_reason(LCD.left) == "used"
    out.append(w.frames[m:])
  assert out[0] == out[1]


@pytest.mark.parametrize("lat_waiting", [True, False])
@pytest.mark.parametrize("path", sorted(STANDING))
def test_standing_engagement_then_following_the_lead_past_30_kph_never_with_that_signal(path, lat_waiting):
  # (5) standing with the turn signal on (the soft hold, or the lead 12 m ahead), the brake release engages; the lead
  # drives off and the car follows to 60 km/h: no lane change with that signal; off and on again: a new signal
  p = STANDING[path]

  def scene(w):
    for kph in range(0, 61, 2):  # 0 -> 60 km/h in 3.1 s
      w.cs.vEgo = w.cs.vEgoCluster = kph * KPH
      w.step(2)
    w.seconds(3.0)

  w, _, m = _pair(scene, kph=0.0, lat_waiting=lat_waiting, lead=p["lead_distance"], standing_brake=p["frames"] / 100)
  assert w.start_after(m) is None and all(f[1] == LCS.off for f in w.frames[m:])
  w.blinker(None)
  w.step()
  m2 = w.mark()
  w.blinker("left")
  w.seconds(3.0)
  assert w.start_after(m2) == _new_signal_start()


def test_base_code_did_not_engage_at_the_brake_release_with_the_signal():
  for kph, lead, brake_s in ((60.0, 0.0, 1.0), (0.0, 0.0, 0.8), (0.0, 12.0, 0.3)):
    w = _disengage_with_the_signal(kph=kph, base=True, lead=lead, standing_brake=brake_s)
    _release(w, "brake")
    w.seconds(1.0)
    assert not w.cc.enabled


# ---- (6) the accelerator, the first start, SET / RES and the brake release without a turn signal: as before

def _random_inputs(seed, frames=3000):
  rng = random.Random(seed)
  values = {"enabled": False, "driving": True, "cruise_available": True, "brake_pressed": False, "gas_pressed": False,
            "v_ego": 10.0, "v_ego_cluster": 10.0, "a_ego": 0.0, "steering_angle_deg": 0.0, "blinker": False, "hold": False,
            "cancel_pressed": False, "set_resume_released": False, "lead_distance": 0.0,
            "disengage_on_accelerator": False, "authority": True, "entry_ok": True, "comma_ready": True}
  rows = []
  for f in range(frames):
    if rng.random() < 0.03:
      values["brake_pressed"] = not values["brake_pressed"]
    if rng.random() < 0.02:
      values["gas_pressed"] = not values["gas_pressed"]
    if rng.random() < 0.01:
      values["blinker"] = not values["blinker"]
    if rng.random() < 0.005:
      values["enabled"] = not values["enabled"]
    if rng.random() < 0.01:
      v = rng.choice((0.0, 0.0, 2.0, 8.0, 15.0, 30.0))
      values["v_ego"] = values["v_ego_cluster"] = v
    if rng.random() < 0.01:
      values["lead_distance"] = rng.choice((0.0, 5.0, 12.0, 25.0))
    if rng.random() < 0.005:
      values["steering_angle_deg"] = rng.choice((0.0, 10.0, 30.0, 80.0))
    values["a_ego"] = -1.0 if values["brake_pressed"] else 0.0
    values["authority"] = rng.random() > 0.05
    values["cancel_pressed"] = rng.random() < 0.002
    values["set_resume_released"] = rng.random() < 0.002
    rows.append(PedalResumeInputs(now_ns=SETTLE_NS + f * FRAME_NS, **values))
  return rows


@pytest.mark.parametrize("seed", range(20))
def test_random_pedals_differ_only_after_a_brake_release_with_the_turn_signal(seed):
  rows = _random_inputs(seed)
  new, base = PedalResume(), BasePedalResume()
  new_off, base_off = PedalResume(), BasePedalResume()
  release_with_signal = None
  prev_brake = prev_gas = False
  for i in rows:
    if prev_brake and not i.brake_pressed:
      # a brake release that is not also an accelerator moment, with the turn signal on
      release_with_signal = i.now_ns if i.blinker and i.gas_pressed == prev_gas else None
    prev_brake, prev_gas = i.brake_pressed, i.gas_pressed
    n, b = new.update(i), base.update(i)
    if n != b:
      # only the new starts, only within the panda wait after a brake release with the turn signal on
      assert n and not b and release_with_signal is not None and i.now_ns - release_with_signal <= AUTHORITY_WAIT_NS
    off = dataclasses.replace(i, blinker=False)
    assert new_off.update(off) == base_off.update(off)


@pytest.mark.parametrize("kph", [0, 15, 50, 100])
def test_accelerator_with_the_turn_signal_is_as_before(kph):
  for blinker in (False, True):
    v = {"v_ego": kph * KPH, "v_ego_cluster": kph * KPH, "blinker": blinker}
    for policy in (PedalResume, BasePedalResume):
      p = Pedals(policy, **v)
      assert p.step(gas_pressed=True)
      p = Pedals(policy, **v, authority=False)
      assert not p.step(gas_pressed=True)
      assert not any(p.hold(100, gas_pressed=True))
      assert p.step(authority=True)  # the release


@pytest.mark.parametrize("side", ["left", "right"])
@pytest.mark.parametrize("speed", [3.0, 10.0, 25.0])
def test_first_start_with_the_turn_signal_on_as_before(monkeypatch, tmp_path, speed, side):
  results = []
  for blinker in (False, True):
    runtime = _runtime(monkeypatch, tmp_path)
    _moving_in_drive(runtime, speed)
    setattr(runtime.cs, f"{side}Blinker", blinker)
    runtime.cs.gasPressed = True
    results.append(runtime.step(GAS))
  assert results == [True, True]


def test_set_resume_engagement_after_a_blocked_brake_release_is_as_before():
  # the brake release blocked by the wheel (75 degrees), then SET / RES: the same with the code before
  out = []
  for base in (False, True):
    w = _disengage_with_the_signal(base=base)
    w.cs.steeringAngleDeg = 75.0
    m = _release(w, "brake")
    w.cs.steeringAngleDeg = 0.0
    w.seconds(1.0)
    assert not w.cc.enabled
    w.cc.enabled = True  # SET / RES
    w.seconds(3.0)
    out.append(w.frames[m:])
  assert out[0] == out[1]


def test_brake_release_without_a_turn_signal_is_as_before():
  for kph, lead, frames in ((60, 0.0, 30), (15, 0.0, 30), (0, 0.0, 80), (0, 12.0, 30), (0, 0.0, 30), (0, 25.0, 30)):
    v = {"v_ego": kph * KPH, "v_ego_cluster": kph * KPH, "lead_distance": lead}
    assert Pedals(**v).brake_release(frames) == Pedals(BasePedalResume, **v).brake_release(frames)


def test_world_harness_release_frame():
  # the scenes above: the release frame starts the pedal resume at its first 10 ms step (panda authority given)
  w = _disengage_with_the_signal()
  m = _release(w, "brake")
  assert w.frames[m][0] and not w.frames[m - 1][0]
