"""Always-on lateral (steering.always_on): selfdrived runtime, vehicle support and gateway condition."""
from types import SimpleNamespace

import pytest

from opendbc.car.hyundai.values import HyundaiFlags
from opendbc.car.structs import car
from opendbc.safety import ALTERNATIVE_EXPERIENCE
from openpilot.cereal import custom, log
from openpilot.kovapilot.bridges.always_lateral_runtime import TX_BLOCKED_LIMIT, AlwaysLateralRuntime
from openpilot.kovapilot.config.kova_params import KovaParamsError
from openpilot.kovapilot.gateway import native_longitudinal
from openpilot.kovapilot.vehicle.always_lateral import (always_on_lateral_enabled, always_on_lateral_supported, apply_always_on_lateral,
                                                        lfa_button_engages, read_always_on_steering)
from openpilot.selfdrive.selfdrived.events import Events
# KOVA kova_adrvonly2_1210 (proposed): the KOVA flags are in CarParams.kovaFlags
from opendbc.car.kova_flags import KovaFlags
from openpilot.kovapilot.tests.kova_flags_compat_1210 import KOVA_OLD_CANFD_ANGLE_STEERING, kova_flags_kw

EventName = log.OnroadEvent.EventName
ALERTS = (EventName.alwaysLateralEngaged, EventName.alwaysLateralDisengaged, EventName.alwaysLateralUnavailable)


def _cp(*, canfd=True, always_on=True, brand="hyundai", model="hyundaiCanfd", steer="angle", **kwargs):
  flags = int(HyundaiFlags.CANFD | KOVA_OLD_CANFD_ANGLE_STEERING) if canfd else 0
  return car.CarParams.new_message(brand=brand, **kova_flags_kw(flags), steerControlType=steer, safetyConfigs=[{"safetyModel": model}],
                                   alternativeExperience=ALTERNATIVE_EXPERIENCE.ALWAYS_ON_LATERAL if always_on else 0, **kwargs)


class SM(dict):
  def __init__(self):
    # kova_up10_1215 5부 B: our monitoring off reason is in kovaDriverMonitoring
    super().__init__(driverMonitoringState=log.DriverMonitoringState.new_message(),
                     kovaDriverMonitoring=custom.KovaDriverMonitoring.new_message(),
                     pandaStates=[log.PandaState.new_message(safetyModel="hyundaiCanfd")])
    self.updated = {"pandaStates": False}

  def all_checks(self, services=None):
    return True


class Drive:
  def __init__(self, cp=None):
    self.rt = AlwaysLateralRuntime(_cp() if cp is None else cp)
    self.sm = SM()
    self.cs = car.CarState.new_message(gearShifter="drive", vEgo=20.0)
    self.enabled = False

  def step(self, *event_names, lfa=False, n=1):
    added = []
    for _ in range(n):
      self.cs.buttonEvents = [{"type": "lkas", "pressed": True}] if lfa else []
      events = Events()
      for name in event_names:
        events.add(name)
      self.rt.update(self.cs, self.sm, events, self.enabled)
      added += [name for name in events.names if name in ALERTS]
    return added

  def panda(self, tx_blocked):
    self.sm["pandaStates"][0].safetyTxBlocked = tx_blocked
    self.sm.updated["pandaStates"] = True
    self.step()
    self.sm.updated["pandaStates"] = False

  def cruise_engage_then_cancel(self):
    self.enabled = True
    self.step()
    self.enabled = False
    return self.step()


def test_off_without_the_carparams_flag():
  d = Drive(_cp(always_on=False))
  d.enabled = True
  assert d.step() == []
  d.enabled = False
  assert d.step(lfa=True) == []
  assert not d.rt.engaged and not d.rt.active


def test_cruise_engagement_outlives_cruise_with_one_alert():
  d = Drive()
  assert not d.rt.engaged
  d.enabled = True
  assert d.step() == []  # openpilot owns lateral, no extra alert
  assert d.rt.engaged and d.rt.active
  d.enabled = False
  assert d.step() == [EventName.alwaysLateralEngaged]
  assert d.rt.engaged and d.rt.active
  assert d.step(n=50) == []


def test_brake_keeps_steering():
  d = Drive()
  d.cruise_engage_then_cancel()
  d.cs.brakePressed = True
  assert d.step(n=50) == []
  assert d.rt.engaged and d.rt.active
  d.cs.brakePressed = False
  d.step()
  assert d.rt.active
  d.cs.regenBraking = True
  d.step()
  assert not d.rt.active


def test_brake_that_ends_cruise_keeps_steering():
  d = Drive()
  d.enabled = True
  d.step()
  # the brake disengages openpilot (cruise), always-on lateral keeps steering with one alert
  d.cs.brakePressed = True
  d.enabled = False
  assert d.step() == [EventName.alwaysLateralEngaged]
  assert d.rt.engaged and d.rt.active
  assert d.step(EventName.pedalPressed, n=20) == []
  assert d.rt.active


def test_panda_blocking_our_steering_while_braking_turns_it_off():
  d = Drive()
  d.cruise_engage_then_cancel()
  d.cs.brakePressed = True
  d.panda(100)
  d.panda(100 + 2 * TX_BLOCKED_LIMIT + 10)
  assert d.rt.engaged  # one interval can be the copy count read a little later (000007b0)
  d.panda(100 + 4 * TX_BLOCKED_LIMIT + 20)
  assert not d.rt.engaged


# kova_handover_1201 (janpoo 12/01 21:31, plan approved 21:33): with always-on steering alone the driver's grip does not
# stop the steering any more, the same path as with cruise engaged; the carcontroller hands the wheel over. Before it
# paused until 0.5 s after the release (000007c2/000007c3: 45 times, the cluster LFA icon green to white each time).
def test_driver_steering_keeps_steering_without_alerts():
  d = Drive()
  d.cruise_engage_then_cancel()
  for torque in (300.0, -300.0, 900.0):
    d.cs.steeringPressed = True
    d.cs.steeringTorque = torque
    for _ in range(300):
      assert d.step() == []
      assert d.rt.engaged and d.rt.active
    d.cs.steeringPressed = False
    d.cs.steeringTorque = 0.0
    assert d.step(n=5) == []
    assert d.rt.active


def test_driver_steering_and_cruise_take_the_same_path():
  # the grip changes nothing in the runtime, whether cruise is engaged or always-on steering steers alone
  for enabled in (True, False):
    d = Drive()
    d.cruise_engage_then_cancel()
    d.enabled = enabled
    d.step()
    before = (d.rt.engaged, d.rt.active, d.rt.state)
    d.cs.steeringPressed = True
    d.cs.steeringTorque = 400.0
    d.step(n=100)
    assert (d.rt.engaged, d.rt.active, d.rt.state) == before


@pytest.mark.parametrize("gear", ["park", "reverse"])
def test_park_or_reverse_pauses(gear):
  # janpoo 11/29 (vault 10-Rules/FEATURE_DEFINITIONS.md): N, P or R pauses always-on steering, back in Drive it steers
  # again without a new request, whatever the automatic cruise setting (before: turned it off)
  d = Drive()
  d.cruise_engage_then_cancel()
  d.cs.gearShifter = gear
  assert d.step() == []
  assert d.rt.engaged and not d.rt.active
  d.cs.gearShifter = "drive"
  d.step(n=10)
  assert d.rt.engaged and d.rt.active


def test_lfa_button_toggles_on_canfd():
  d = Drive()
  assert d.step(lfa=True) == [EventName.alwaysLateralEngaged]
  assert d.rt.engaged and d.rt.active
  assert d.step(lfa=True) == [EventName.alwaysLateralDisengaged]
  assert not d.rt.engaged
  # an entry block refuses the request, cruise-only blocks do not
  assert d.step(EventName.seatbeltNotLatched, lfa=True) == []
  assert not d.rt.engaged
  assert d.step(EventName.wrongCarMode, EventName.pedalPressed, lfa=True) == [EventName.alwaysLateralEngaged]


def test_lfa_button_is_not_an_engagement_on_can():
  # panda safety does not read the LFA button on CAN cars, so openpilot must not use it either
  d = Drive(_cp(canfd=False, model="hyundai", steer="torque"))
  assert d.step(lfa=True) == []
  assert not d.rt.engaged
  d.cruise_engage_then_cancel()
  assert d.rt.engaged
  assert d.step(lfa=False) == []


def test_lfa_while_openpilot_engaged_drops_it_after_cruise():
  d = Drive()
  d.enabled = True
  d.step()
  d.step(lfa=True)
  assert not d.rt.engaged
  d.enabled = False
  assert d.step() == []
  assert not d.rt.engaged


# the driver's door is no fault since janpoo 11/30: driving it keeps steering with a warning (test_driver_condition.py)
@pytest.mark.parametrize("event", [EventName.controlsMismatch, EventName.canError, EventName.commIssue, EventName.steerUnavailable,
                                   EventName.steerTempUnavailable, EventName.calibrationInvalid])
def test_system_faults_turn_it_off_with_take_control(event):
  d = Drive()
  d.cruise_engage_then_cancel()
  assert d.step(event) == [EventName.alwaysLateralUnavailable]
  assert not d.rt.engaged


@pytest.mark.parametrize("event", [EventName.accFaulted, EventName.radarFault, EventName.steerTempUnavailableSilent, EventName.cruiseDisabled,
                                   EventName.pedalPressed, EventName.buttonCancel, EventName.wrongCarMode])
def test_cruise_only_events_keep_it(event):
  d = Drive()
  d.cruise_engage_then_cancel()
  assert d.step(event) == []
  assert d.rt.engaged


def test_driver_monitoring_terminal_alert_or_lockout_turns_it_off():
  for field, value in (("alertLevel", "three"), ("lockout", True)):
    d = Drive()
    d.cruise_engage_then_cancel()
    setattr(d.sm["driverMonitoringState"], field, value)
    assert d.step() == [EventName.alwaysLateralUnavailable]
    assert not d.rt.engaged
    # and a new request is refused while it lasts
    d.step(lfa=True)
    assert not d.rt.engaged
  d = Drive()
  d.cruise_engage_then_cancel()
  d.sm["driverMonitoringState"].alertLevel = "two"
  d.step()
  assert d.rt.engaged
  # driver monitoring disabled by the KOVA option keeps the existing behavior
  d.sm["driverMonitoringState"].alertLevel = "three"
  d.sm["kovaDriverMonitoring"].disableReason = "session"
  d.step()
  assert d.rt.engaged


def test_panda_blocking_our_steering_turns_it_off():
  d = Drive()
  d.cruise_engage_then_cancel()
  d.panda(100)
  d.panda(100 + TX_BLOCKED_LIMIT - 1)  # a few frames can race a brake press
  assert d.rt.engaged
  d.panda(100 + 2 * TX_BLOCKED_LIMIT + 10)
  assert d.rt.engaged  # one interval can be the copy count read a little later (000007b0)
  d.panda(100 + 4 * TX_BLOCKED_LIMIT + 20)
  assert not d.rt.engaged


def test_copy_count_read_late_keeps_it():
  # 000007b0: pandaStates and the returned rejected copies are read at different moments, blocked minus copies ran from
  # -6 to +6 per interval, every +5 or +6 right after a -5 or -6, never 5 or more twice in a row
  # 000007b0: 막힘-사본이 한 칸에 -6~+6으로 흔들렸다. 두 칸 잇따라가 아니면 끄지 않는다.
  d = Drive()
  d.cruise_engage_then_cancel()
  blocked = 100
  d.panda(blocked)
  for excess in (-6, 6, 0, -5, 5, 0, 1, -1, -5, 5, 0) * 5:
    blocked += 10
    d.cs.copyTxRejected += 10 - excess
    d.panda(blocked)
    assert d.rt.engaged, excess
  d.panda(blocked + 6)
  d.panda(blocked + 12)  # 5 or more in two intervals in a row: panda refuses our steering
  assert not d.rt.engaged


def test_panda_blocks_are_ignored_while_openpilot_is_engaged_or_paused():
  d = Drive()
  d.enabled = True
  d.step()
  d.panda(0)
  d.panda(500)
  d.panda(1000)
  assert d.rt.engaged
  d.enabled = False
  d.step()
  d.cs.gearShifter = "neutral"  # paused (kova_handover_1201: the driver's grip is no pause any more)
  d.step()
  d.panda(1500)
  d.panda(2000)
  assert d.rt.engaged


def test_panda_blocking_our_steering_while_the_driver_steers_turns_it_off():
  # kova_handover_1201: steering stays on while the driver holds the wheel, so panda blocking our frames then still counts
  d = Drive()
  d.cruise_engage_then_cancel()
  d.cs.steeringPressed = True
  d.cs.steeringTorque = 500.0
  d.panda(100)
  d.panda(100 + 2 * TX_BLOCKED_LIMIT + 10)
  assert d.rt.engaged
  d.panda(100 + 4 * TX_BLOCKED_LIMIT + 20)
  assert not d.rt.engaged


def test_vehicle_support():
  assert always_on_lateral_supported(_cp())
  assert always_on_lateral_supported(_cp(canfd=False, model="hyundai", steer="torque"))
  assert always_on_lateral_supported(_cp(canfd=False, model="hyundaiLegacy", steer="torque"))
  assert always_on_lateral_supported(car.CarParams.new_message(brand="hyundai", steerControlType="torque",
                                     safetyConfigs=[{"safetyModel": "noOutput"}, {"safetyModel": "hyundaiCanfd"}]))
  assert not always_on_lateral_supported(car.CarParams.new_message(brand="hyundai", steerControlType="torque", safetyConfigs=[]))
  assert not always_on_lateral_supported(_cp(brand="toyota", model="toyota", steer="torque"))
  assert not always_on_lateral_supported(_cp(model="noOutput"))
  assert not always_on_lateral_supported(_cp(steer="curvature"))
  for field in ("passive", "dashcamOnly", "notCar"):
    assert not always_on_lateral_supported(_cp(**{field: True}))
  assert lfa_button_engages(_cp()) and not lfa_button_engages(_cp(canfd=False))
  assert not lfa_button_engages(_cp(brand="kia"))


def test_apply_flag_once_per_session():
  cp = _cp(always_on=False)
  cp.alternativeExperience = ALTERNATIVE_EXPERIENCE.ALLOW_AEB
  assert apply_always_on_lateral(cp, True)
  assert always_on_lateral_enabled(cp)
  assert cp.alternativeExperience == ALTERNATIVE_EXPERIENCE.ALLOW_AEB | ALTERNATIVE_EXPERIENCE.ALWAYS_ON_LATERAL
  # KOVA kova_lfabtn_1208 (janpoo 12/08 18:03 A): this CAN FD car keeps the flag with the setting off (the LFA button), LfaOnly set
  # KOVA kova_lfabtn_1208: CAN FD 차는 설정 끔이어도 비트 켬(LFA 버튼) + LfaOnly 칸 켬 — 옛 기대값(비트 0)을 새 뜻으로.
  assert apply_always_on_lateral(cp, False) and bool(cp.kovaFlags & KovaFlags.ALWAYS_ON_LATERAL_LFA_ONLY)
  assert cp.alternativeExperience == ALTERNATIVE_EXPERIENCE.ALLOW_AEB | ALTERNATIVE_EXPERIENCE.ALWAYS_ON_LATERAL
  unsupported = _cp(always_on=False, passive=True)
  assert not apply_always_on_lateral(unsupported, True)
  assert unsupported.alternativeExperience == 0


def test_read_setting_fails_closed():
  assert read_always_on_steering(SimpleNamespace(values=lambda: {"steering.always_on": 1}))
  assert not read_always_on_steering(SimpleNamespace(values=lambda: {"steering.always_on": 0}))

  def broken():
    raise KovaParamsError("bad")
  assert not read_always_on_steering(SimpleNamespace(values=broken))
  assert not read_always_on_steering(SimpleNamespace(values=dict))


def test_gateway_condition_follows_carparams():
  class Params:
    def __init__(self, raw):
      self.raw = raw

    def get(self, key):
      return self.raw if key == "CarParams" else None

    def get_bool(self, key):
      return False

  condition = "independentLateralControl"
  assert native_longitudinal.vehicle_dependency_conditions(Params(None))[condition] == "unknown"
  assert native_longitudinal.vehicle_dependency_conditions(Params(b"bad"))[condition] == "unknown"
  assert native_longitudinal.vehicle_dependency_conditions(Params(_cp().to_bytes()))[condition] == "met"
  assert native_longitudinal.vehicle_dependency_conditions(Params(_cp(passive=True).to_bytes()))[condition] == "unsupported"
  assert native_longitudinal.vehicle_dependency_conditions(Params(_cp(brand="toyota").to_bytes()))[condition] == "unsupported"


# kova_drive2_1201 (000007c3 16:48:50.43, 16:49:01.37, 16:49:03.93): with always-on steering alone the driver's nudge toward
# the lane change side paused steering, so DesireHelper ended the lane change before it could start.
def _lane_change(d, state, direction):
  m = log.ModelDataV2.new_message()
  m.meta.laneChangeState = state
  m.meta.laneChangeDirection = direction
  d.sm["modelV2"] = m


@pytest.mark.parametrize("state", ["preLaneChange", "laneChangeStarting"])
@pytest.mark.parametrize("direction,torque", [("left", 300.0), ("right", -300.0)])
def test_lane_change_nudge_keeps_steering(state, direction, torque):
  d = Drive()
  d.cruise_engage_then_cancel()
  assert d.rt.active
  _lane_change(d, state, direction)
  d.cs.steeringPressed = True
  d.cs.steeringTorque = torque
  d.step(n=20)
  assert d.rt.engaged and d.rt.active
  d.cs.steeringPressed = False
  d.step()
  assert d.rt.active


@pytest.mark.parametrize("direction,torque", [("left", -300.0), ("right", 300.0)])
def test_steering_away_from_the_lane_change_keeps_steering(direction, torque):
  # kova_handover_1201: as with cruise engaged (an automatic lane change ends by AutoLaneChange opposite_steer)
  d = Drive()
  d.cruise_engage_then_cancel()
  _lane_change(d, "preLaneChange", direction)
  d.cs.steeringPressed = True
  d.cs.steeringTorque = torque
  d.step(n=20)
  assert d.rt.engaged and d.rt.active


def test_nudge_after_the_lane_change_ends_keeps_steering():
  d = Drive()
  d.cruise_engage_then_cancel()
  _lane_change(d, "preLaneChange", "right")
  d.cs.steeringPressed = True
  d.cs.steeringTorque = -300.0
  d.step(n=5)
  assert d.rt.active
  _lane_change(d, "off", "none")
  d.step()
  assert d.rt.engaged and d.rt.active
