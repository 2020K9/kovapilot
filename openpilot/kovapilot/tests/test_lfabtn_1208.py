"""KOVA kova_lfabtn_1208 (janpoo 12/08 17:40·18:03 A): the LFA button turns comma steering on and off whatever the always-on
lateral setting on Hyundai CAN FD cars. Setting off there = panda flag ALWAYS_ON_LATERAL + CarParams.kovaAlwaysOnLateralLfaOnly:
a cruise engagement steers only with cruise, the LFA button arms always-on lateral (it then outlives cruise), LFA while cruise
steers turns the steering off (cruise on), a new cruise engagement turns it on again. Setting on and CAN cars are unchanged.
KOVA kova_lfabtn_1208: 설정 끔 CAN FD 차에서 LFA 로 켜고 끄기·크루즈 조향은 크루즈와 같이 꺼짐·켬 차와 CAN 차는 그대로."""
import json
import os
import random

import pytest

from opendbc.safety import ALTERNATIVE_EXPERIENCE
from openpilot.cereal import log
from openpilot.kovapilot.bridges import always_lateral_runtime as alr
from openpilot.kovapilot.bridges.always_lateral_runtime import AlwaysLateralRuntime
from openpilot.kovapilot.tests import test_always_lateral_runtime as tal  # module import: its tests are not collected again
from openpilot.kovapilot.vehicle.always_lateral import (always_on_lateral_enabled, always_on_lateral_lfa_only, apply_always_on_lateral,
                                                        lfa_button_engages)
from openpilot.selfdrive.selfdrived.events import Events
# KOVA kova_adrvonly2_1210 (proposed): the KOVA flags are in CarParams.kovaFlags
from opendbc.car.kova_flags import KovaFlags

EventName = log.OnroadEvent.EventName
AOL = ALTERNATIVE_EXPERIENCE.ALWAYS_ON_LATERAL
ALERTS = tal.ALERTS
ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))


def _session(setting, canfd=True):
  """card: apply_always_on_lateral on a fresh CarParams (bit off) with the saved setting."""
  if canfd:
    cp = tal._cp(always_on=False)
  else:
    cp = tal._cp(always_on=False, canfd=False, model="hyundai", steer="torque")
  apply_always_on_lateral(cp, setting)
  return cp


class Drive(tal.Drive):
  def __init__(self, cp):
    super().__init__(cp)

  def state(self):
    return (self.rt.state, self.rt.engaged, self.rt.active, self.rt.paused, self.rt.driver_off)


# *** card / vehicle: the flag and the field ***

def test_card_flags_per_car_and_setting():
  for setting, canfd, bit, lfa_only in ((False, True, True, True), (True, True, True, False),
                                        (False, False, False, False), (True, False, True, False)):
    cp = _session(setting, canfd)
    assert always_on_lateral_enabled(cp) is bit, (setting, canfd)
    assert bool(cp.alternativeExperience & AOL) is bit
    assert always_on_lateral_lfa_only(cp) is lfa_only, (setting, canfd)
    assert bool(cp.kovaFlags & KovaFlags.ALWAYS_ON_LATERAL_LFA_ONLY) is lfa_only
  # a car without always-on lateral support gets neither, whatever the setting
  for setting in (False, True):
    cp = tal._cp(always_on=False, passive=True)
    assert not apply_always_on_lateral(cp, setting)
    assert cp.alternativeExperience == 0 and not cp.kovaFlags & KovaFlags.ALWAYS_ON_LATERAL_LFA_ONLY
  # once per session: the setting turned on again clears the field, off sets it again (CAN FD)
  cp = _session(False)
  assert apply_always_on_lateral(cp, True) and not cp.kovaFlags & KovaFlags.ALWAYS_ON_LATERAL_LFA_ONLY
  assert apply_always_on_lateral(cp, False) and bool(cp.kovaFlags & KovaFlags.ALWAYS_ON_LATERAL_LFA_ONLY)
  assert lfa_button_engages(cp)


def test_applied_value_is_the_saved_setting():
  from openpilot.kovapilot.gateway.apply_states import ALWAYS_ON_KEY, _session_flags
  for setting, canfd in ((False, True), (True, True), (False, False), (True, False)):
    flags = _session_flags(_session(setting, canfd))
    assert flags.flag[ALWAYS_ON_KEY] is setting, (setting, canfd)
    assert flags.takes[ALWAYS_ON_KEY]


def test_setting_definition_and_text():
  with open(os.path.join(ROOT, "openpilot/kovapilot/config/kova_params.json"), encoding="utf-8") as f:
    settings = {s["key"]: s for s in json.load(f)["settings"]}
  s = settings["steering.always_on"]
  # key, titles, default, off value, readers, condition and place are kept
  assert (s["groupId"], s["order"], s["defaultValue"], s["offValue"], s["options"]) == ("engagement", 110, 0, 0, [0, 1])
  assert s["title"] == {"ko": "항시 조향", "en": "Always-on steering"} == s["statusTitle"]
  assert s["readers"] == ["openpilot.kovapilot.vehicle.always_lateral"]
  assert [d["condition"] for d in s["dependencies"]] == ["independentLateralControl"]
  assert (s["applyPolicy"], s["savePolicy"]) == ("restart", "anytime")
  ko, en = s["description"]["ko"], s["description"]["en"]
  assert "LFA 버튼(CAN FD 차량)은 이 설정과 상관없이 콤마 조향을 켜고 끄며" in ko
  assert "크루즈로 켠 조향 보조를 크루즈가 꺼진 뒤(브레이크·CANCEL)에도 이어 갑니다" in ko
  assert "다음 시동부터 적용됩니다." in ko and "Applies from the next start." in en
  assert "whatever this setting" in en and "continues after cruise turns off (brake, CANCEL)" in en
  with open(os.path.join(ROOT, "docs/kovapilot/KOVA_PARAMS.md"), encoding="utf-8") as f:
    assert "kovaAlwaysOnLateralLfaOnly" in f.read()


def test_controlsd_sends_the_engaged_field():
  with open(os.path.join(ROOT, "openpilot/selfdrive/controls/controlsd.py"), encoding="utf-8") as f:
    src = f.read()
  line = "CC.kovaAlwaysOnLateralEngaged = bool(getattr(ss, \"alwaysOnLateralEngaged\", False))"
  assert src.count(line) == 1
  i = src.index(line)
  assert "KOVA kova_lfabtn_1208" in src[i - 600:i]


# *** runtime: the setting off on an LFA car ***

def test_lfa_only_lfa_turns_it_on_and_off():
  d = Drive(_session(False))
  assert d.rt.available and d.rt.lfa_button and not d.rt.cruise_arms
  assert d.step(lfa=True) == [EventName.alwaysLateralEngaged]
  assert d.rt.engaged and d.rt.active
  assert d.step(n=100) == []
  assert d.step(lfa=True) == [EventName.alwaysLateralDisengaged]
  assert not d.rt.engaged and not d.rt.active and d.rt.driver_off


def test_lfa_only_cruise_alone_is_the_setting_off():
  off = Drive(tal._cp(always_on=False))  # no flag: the runtime does nothing (the setting off before)
  new = Drive(_session(False))
  for d in (off, new):
    seq = []
    for enabled, n in ((False, 50), (True, 300), (False, 300), (True, 10), (False, 10)):
      d.enabled = enabled
      seq.append((d.step(n=n), d.state()[1:]))
    d.seq = seq
  assert new.seq == off.seq
  assert all(s == ([], (False, False, False, False)) for s in new.seq)


def test_lfa_only_lfa_with_cruise_turns_only_the_steering_off_then_arms():
  d = Drive(_session(False))
  d.enabled = True
  d.step()  # cruise engages: no always-on lateral, cruise steers (controlsd: ss.active and not driverOff)
  assert not d.rt.engaged and not d.rt.driver_off
  assert d.step(lfa=True) == [EventName.alwaysLateralDisengaged]  # steering off, cruise drives on
  assert d.rt.driver_off and not d.rt.engaged
  assert d.step(n=50) == []
  assert d.step(lfa=True) == [EventName.alwaysLateralEngaged]  # steering on again: always-on lateral (the LFA button armed it)
  assert d.rt.engaged and d.rt.active and not d.rt.driver_off
  d.enabled = False  # cruise ends (brake, CANCEL): steering goes on, its own small alert as with the setting on
  assert d.step(n=200) == [EventName.alwaysLateralEngaged]
  assert d.rt.engaged and d.rt.active


def test_lfa_only_new_cruise_engagement_turns_steering_on_again():
  d = Drive(_session(False))
  d.enabled = True
  d.step()
  d.step(lfa=True)
  assert d.rt.driver_off
  d.enabled = False
  d.step(n=20)
  assert d.rt.driver_off and not d.rt.engaged  # the driver choice holds while cruise is off
  d.enabled = True
  assert d.step() == []  # a new cruise engagement: steering on with cruise, no always-on lateral
  assert not d.rt.driver_off and not d.rt.engaged


def test_lfa_only_armed_keeps_steering_after_cruise_and_brake():
  d = Drive(_session(False))
  d.step(lfa=True)
  for enabled in (True, False, True, False):
    d.enabled = enabled
    added = d.step(EventName.pedalPressed, n=30)
    assert added == ([] if enabled else [EventName.alwaysLateralEngaged])  # cruise ended: always-on lateral steers alone
    assert d.rt.engaged and d.rt.active
  d.cs.regenBraking = True
  d.step()
  assert d.rt.engaged and not d.rt.active  # regen pauses
  d.cs.regenBraking = False
  d.step()
  assert d.rt.active


@pytest.mark.parametrize("gear", ["park", "reverse", "neutral"])
def test_lfa_only_gear_pauses_and_drive_resumes(gear):
  d = Drive(_session(False))
  d.step(lfa=True)
  d.cs.gearShifter = gear
  assert d.step(EventName.wrongGear, n=20) == []
  assert d.rt.engaged and d.rt.paused and not d.rt.active
  d.cs.gearShifter = "drive"
  assert d.step(n=2) == []
  assert d.rt.active and not d.rt.paused


@pytest.mark.parametrize("event", [EventName.steerUnavailable, EventName.controlsMismatch, EventName.canError])
def test_lfa_only_faults_turn_it_off_with_take_control(event):
  d = Drive(_session(False))
  d.step(lfa=True)
  assert d.step(event) == [EventName.alwaysLateralUnavailable]
  assert not d.rt.engaged


def test_lfa_only_monitoring_last_alert_and_panda_block_turn_it_off():
  d = Drive(_session(False))
  d.step(lfa=True)
  d.sm["driverMonitoringState"].alertLevel = log.DriverMonitoringState.AlertLevel.three
  assert d.step() == [EventName.alwaysLateralUnavailable]
  d.sm["driverMonitoringState"].alertLevel = log.DriverMonitoringState.AlertLevel.none
  d = Drive(_session(False))
  d.step(lfa=True)
  d.panda(100)
  d.panda(100 + 2 * alr.TX_BLOCKED_LIMIT)
  d.panda(100 + 4 * alr.TX_BLOCKED_LIMIT)
  assert not d.rt.engaged


def test_lfa_only_no_entry_blocks_the_lfa_press():
  d = Drive(_session(False))
  assert d.step(EventName.seatbeltNotLatched, lfa=True) == []
  assert not d.rt.engaged


def test_can_car_setting_off_ignores_lfa():
  d = Drive(_session(False, canfd=False))
  assert not d.rt.available
  d.step(lfa=True)
  d.enabled = True
  d.step(lfa=True)
  assert d.state()[1:] == (False, False, False, False)


# *** runtime: the setting on is the old runtime (frozen copy of 094caf043 update, compared on random drives) ***

def _old_update(self, CS, sm, events, enabled):
  if not self.available:
    return
  lfa_pressed = self.lfa_button and any(be.type == alr.ButtonType.lkas and be.pressed for be in CS.buttonEvents)
  cruise_engaged = enabled and not self.enabled_prev
  self.enabled_prev = enabled
  dm = sm['driverMonitoringState']
  dm_terminal = not alr.monitoring_is_disabled(sm) and (dm.lockout or dm.alertLevel == alr.AlertLevel.three)
  park_or_reverse = CS.gearShifter in (alr.GearShifter.park, alr.GearShifter.reverse)
  rejected = self._safety_rejected(sm, CS, self.active and not enabled)
  system_fault = (alr.has_event_type(events, alr.ET.IMMEDIATE_DISABLE, alr.DRIVER_CONDITION_EVENTS) or
                  alr.has_event_type(events, alr.ET.SOFT_DISABLE, alr.DRIVER_CONDITION_EVENTS))
  other_fault = (dm_terminal or rejected or alr.has_event_type(events, alr.ET.IMMEDIATE_DISABLE, alr.PAUSE_EVENTS) or
                 alr.has_event_type(events, alr.ET.SOFT_DISABLE, alr.PAUSE_EVENTS))
  driver_condition = any(name in alr.DRIVER_CONDITION_EVENTS for name in events.names)
  pause_only = not other_fault and (CS.gearShifter in alr.GEAR_CHANGE_GEARS or (driver_condition and alr.stopped(CS)))
  if self.engaged and pause_only and not lfa_pressed:
    self.paused = True
    self.active = False
    self.owner_prev = self.engaged and not enabled
    return
  self.paused = False
  steering = self.engaged or (enabled and not self.driver_off)
  toggle_off = lfa_pressed and steering
  request = cruise_engaged or (lfa_pressed and not steering and not alr.has_event_type(events, alr.ET.NO_ENTRY))
  was_engaged = self.engaged
  self.state = alr.next_lateral_state(self.state, alr.LateralInputs(
    mode_enabled=not toggle_off, engage_requested=request, lateral_permitted=not (park_or_reverse or dm_terminal),
    safety_disable=system_fault or rejected, driver_steering=False))
  self.active = self.state is alr.LateralState.ACTIVE and not CS.regenBraking
  if toggle_off:
    self.driver_off = True
  elif self.engaged:
    self.driver_off = False
  owner = self.engaged and not enabled
  if owner and not self.owner_prev:
    events.add(EventName.alwaysLateralEngaged)
  elif was_engaged and not self.engaged and not enabled:
    events.add(EventName.alwaysLateralDisengaged if toggle_off else EventName.alwaysLateralUnavailable)
  elif enabled and toggle_off:
    events.add(EventName.alwaysLateralDisengaged)
  elif enabled and lfa_pressed and self.engaged and not was_engaged:
    events.add(EventName.alwaysLateralEngaged)
  self.owner_prev = owner


class OldRuntime(AlwaysLateralRuntime):
  update = _old_update


EVENT_CHOICES = [[], [], [], [], [], [EventName.pedalPressed], [EventName.wrongGear], [EventName.steerTempUnavailable],
                 [EventName.seatbeltNotLatched], [EventName.controlsMismatch], [EventName.buttonCancel]]


def _random_drive(rt, seed, frames=3000):
  rng = random.Random(seed)
  sm = tal.SM()
  cs = tal.car.CarState.new_message(gearShifter="drive", vEgo=20.0)
  enabled = False
  out = []
  blocked = 0
  for frame in range(frames):
    if rng.random() < 0.01:
      enabled = not enabled
    if rng.random() < 0.004:
      cs.gearShifter = rng.choice(["drive", "drive", "park", "reverse", "neutral"])
    cs.regenBraking = rng.random() < 0.02
    cs.standstill = rng.random() < 0.01
    cs.buttonEvents = [{"type": "lkas", "pressed": True}] if rng.random() < 0.01 else []
    sm["driverMonitoringState"].alertLevel = "three" if rng.random() < 0.002 else "none"
    sm.updated["pandaStates"] = frame % 50 == 0
    if sm.updated["pandaStates"]:
      blocked += rng.choice([0, 0, 0, 6, 12])
      sm["pandaStates"][0].safetyTxBlocked = blocked
    events = Events()
    for name in rng.choice(EVENT_CHOICES) if rng.random() < 0.1 else []:
      events.add(name)
    rt.update(cs, sm, events, enabled)
    out.append((rt.state, rt.active, rt.paused, rt.driver_off, rt.owner_prev, tuple(n for n in events.names if n in ALERTS)))
  return out


@pytest.mark.parametrize("canfd", [True, False])
def test_setting_on_is_the_old_runtime(canfd):
  for seed in range(8):
    cp = _session(True, canfd)
    new, old = _random_drive(AlwaysLateralRuntime(cp), seed), _random_drive(OldRuntime(cp), seed)
    assert new == old, seed
    assert any(o[0] is not alr.LateralState.DISABLED for o in old), seed  # the drives do engage it


def test_lfa_only_differs_from_the_setting_on_only_by_cruise():
  # on the same random drives the LFA-only runtime never engages on a cruise engagement alone (no LFA press that frame)
  for seed in range(8):
    rt = AlwaysLateralRuntime(_session(False))
    rng_out = _random_drive(rt, seed)
    assert any(o[0] is not alr.LateralState.DISABLED for o in rng_out), seed
