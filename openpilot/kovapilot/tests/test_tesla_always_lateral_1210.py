"""KOVA kova_teslaaolimpl_1210 (janpoo 12/10 17:44 'bfayers hw45 기준', 17:57 '브레이크 때 조향 유지 = kova 상시조향', 18:13 '상시조향 켬이
유지, 끔이 끔으로 하여 구현'): always-on lateral (steering.always_on) on the Tesla Model Y HW4.5 (Gen2 layout).

- support: only the Gen2 layout car that is not dashcam only (CarParams.kovaFlags GEN2_LAYOUT and the panda tesla Gen2 param);
  the setting condition and the CarParams flag follow; the setting off (or another Tesla) leaves the flag off.
- on: a TACC engagement arms it; the brake or the stalk ending TACC keeps the steering (one "Always-on Steering Active").
- ends (a new TACC engagement arms it again): hard steering (steerDisengage), the two-pedal gesture and the car's Autosteer
  setting with the small "Always-on Steering Off"; driving with the door or belt open, N or P at 2.5 m/s or more with
  "TAKE CONTROL"; faults and panda blocking our frames as on Hyundai. While the Autosteer setting is on nothing arms it.
- pauses as before: N, P or R slower, R at any speed, the door or belt while stopped; resumes in Drive.
- Hyundai: the same inputs change nothing (no Tesla path there).
KOVA kova_teslaaolimpl_1210: 테슬라 HW4.5 항시 조향 — 지원(HW4.5 만)·설정 조건·켬/끔·브레이크/휠 TACC 끔 = 계속·끝(핸들 세게·두 페달·메뉴 = 작은 끔,
달리며 문·벨트·9 km/h 넘어 N·P = TAKE CONTROL)·메뉴 켬 동안 무장 0·쉼 그대로·현대 바뀜 0.
"""
import pytest

from opendbc.car.hyundai.values import HyundaiFlags
from opendbc.car.structs import car
from opendbc.car.tesla.tests.test_gen2_layout import gen2_fingerprint, get_params
from opendbc.car.tesla.values import CAR, TeslaKovaFlags, TeslaSafetyFlags
from opendbc.safety import ALTERNATIVE_EXPERIENCE
from openpilot.cereal import custom, log
from openpilot.kovapilot.bridges.always_lateral_runtime import TX_BLOCKED_LIMIT, AlwaysLateralRuntime
from openpilot.kovapilot.gateway import native_longitudinal
from openpilot.kovapilot.vehicle.always_lateral import (always_on_lateral_enabled, always_on_lateral_supported, apply_always_on_lateral,
                                                        lfa_button_engages, tesla_always_on_lateral)
from openpilot.selfdrive.selfdrived.events import Events
from opendbc.car.kova_flags import KovaFlags
from openpilot.kovapilot.tests.kova_flags_compat_1210 import KOVA_OLD_CANFD_ANGLE_STEERING, kova_flags_kw

EventName = log.OnroadEvent.EventName
ALERTS = (EventName.alwaysLateralEngaged, EventName.alwaysLateralDisengaged, EventName.alwaysLateralUnavailable)
ON = [EventName.alwaysLateralEngaged]
OFF = [EventName.alwaysLateralDisengaged]
TAKE_CONTROL = [EventName.alwaysLateralUnavailable]
GEN2 = int(TeslaKovaFlags.GEN2_LAYOUT | TeslaKovaFlags.GEN2_VEHICLE_BUS)


def _tesla_cp(*, always_on=True, kova=GEN2, param=int(TeslaSafetyFlags.GEN2_LAYOUT), **kwargs):
  return car.CarParams.new_message(brand="tesla", kovaFlags=kova, steerControlType="angle",
                                   safetyConfigs=[{"safetyModel": "tesla", "safetyParam": param}],
                                   alternativeExperience=ALTERNATIVE_EXPERIENCE.ALWAYS_ON_LATERAL if always_on else 0, **kwargs)


def _hyundai_cp():
  flags = int(HyundaiFlags.CANFD | KOVA_OLD_CANFD_ANGLE_STEERING)
  return car.CarParams.new_message(brand="hyundai", **kova_flags_kw(flags), steerControlType="angle",
                                   safetyConfigs=[{"safetyModel": "hyundaiCanfd"}],
                                   alternativeExperience=ALTERNATIVE_EXPERIENCE.ALWAYS_ON_LATERAL)


class SM(dict):
  def __init__(self):
    # kova_up10_1215 5부 B: our monitoring off reason is in kovaDriverMonitoring
    super().__init__(driverMonitoringState=log.DriverMonitoringState.new_message(),
                     kovaDriverMonitoring=custom.KovaDriverMonitoring.new_message(),
                     pandaStates=[log.PandaState.new_message(safetyModel="tesla")])
    self.updated = {"pandaStates": False}

  def all_checks(self, services=None):
    return True


class Drive:
  def __init__(self, cp=None):
    self.rt = AlwaysLateralRuntime(_tesla_cp() if cp is None else cp)
    self.sm = SM()
    self.cs = car.CarState.new_message(gearShifter="drive", vEgo=11.0)
    self.enabled = False

  def step(self, *event_names, n=1):
    added = []
    for _ in range(n):
      events = Events()
      for name in event_names:
        events.add(name)
      self.rt.update(self.cs, self.sm, events, self.enabled)
      added += [name for name in events.names if name in ALERTS]
    return added

  def tacc_on(self):
    self.enabled = True
    return self.step()

  def brake_ends_tacc(self):
    """the brake ends TACC (openpilot disengages in the same step): always-on lateral steers alone"""
    self.cs.brakePressed = True
    self.enabled = False
    return self.step(EventName.pedalPressed, EventName.pcmDisable)

  def release_brake(self):
    self.cs.brakePressed = False
    return self.step()

  def panda(self, tx_blocked):
    self.sm["pandaStates"][0].safetyTxBlocked = tx_blocked
    self.sm.updated["pandaStates"] = True
    self.step()
    self.sm.updated["pandaStates"] = False

  @property
  def steering(self):
    return self.rt.engaged and self.rt.active


def _alone():
  d = Drive()
  assert d.tacc_on() == []
  assert d.brake_ends_tacc() == ON
  assert d.release_brake() == []
  assert d.steering
  return d


# ------------------------------------------------------------------ support, flag, condition
def test_supported_only_on_the_gen2_car():
  cp = get_params(CAR.TESLA_MODEL_Y_HW45, gen2_fingerprint())
  assert cp.kovaFlags & TeslaKovaFlags.GEN2_LAYOUT and not cp.dashcamOnly
  assert tesla_always_on_lateral(cp) and always_on_lateral_supported(cp)
  assert not lfa_button_engages(cp)
  assert always_on_lateral_supported(_tesla_cp())
  for cp in (_tesla_cp(dashcamOnly=True), _tesla_cp(passive=True), _tesla_cp(notCar=True), _tesla_cp(kova=0),
             _tesla_cp(kova=int(TeslaKovaFlags.GEN2_VEHICLE_BUS)), _tesla_cp(param=0),
             car.CarParams.new_message(brand="tesla", kovaFlags=GEN2, steerControlType="angle", safetyConfigs=[{"safetyModel": "noOutput"}])):
    assert not always_on_lateral_supported(cp)


def test_other_tesla_platforms_unsupported():
  # a Gen2 looking car of another platform stays dashcam with noOutput; the regular layout cars are not Gen2
  for candidate in (CAR.TESLA_MODEL_3, CAR.TESLA_MODEL_Y, CAR.TESLA_MODEL_X):
    cp = get_params(candidate, gen2_fingerprint())
    assert not always_on_lateral_supported(cp)
  fp = gen2_fingerprint()
  fp[1].pop(0x3F5, None)  # no vehicle bus: dashcam only
  assert not always_on_lateral_supported(get_params(CAR.TESLA_MODEL_Y_HW45, fp))


def test_gen2_can_receive_layout_does_not_enable_control_features():
  from openpilot.kovapilot.config.setting_conditions import car_facts, longitudinal_state
  from openpilot.kovapilot.lateral.auto_lane_change import tesla_auto_lane_change_supported
  from openpilot.kovapilot.vehicle.stock_auto_cruise import stock_auto_cruise_available

  fp = gen2_fingerprint()
  for alpha_long in (False, True):
    verified = get_params(CAR.TESLA_MODEL_Y_HW45, fp, alpha_long)
    receive_only = get_params(CAR.TESLA_MODEL_Y_L, fp, alpha_long)
    assert verified.kovaFlags == receive_only.kovaFlags
    assert not verified.dashcamOnly and receive_only.dashcamOnly
    assert [str(config.safetyModel) for config in receive_only.safetyConfigs] == ["noOutput"]
    assert longitudinal_state(False, car_facts(verified)) == (True, alpha_long, True)
    assert longitudinal_state(False, car_facts(receive_only)) == (False, False, None)
    for supports in (always_on_lateral_supported, stock_auto_cruise_available, tesla_auto_lane_change_supported):
      assert supports(verified)
      assert not supports(receive_only)


def test_flag_follows_the_setting():
  cp = get_params(CAR.TESLA_MODEL_Y_HW45, gen2_fingerprint())  # a CarParams builder, as card has
  kova_before = cp.kovaFlags
  assert apply_always_on_lateral(cp, True)
  assert always_on_lateral_enabled(cp)
  assert cp.kovaFlags == kova_before and not cp.kovaFlags & KovaFlags.ALWAYS_ON_LATERAL_LFA_ONLY
  assert not apply_always_on_lateral(cp, False)
  assert not always_on_lateral_enabled(cp)
  assert cp.kovaFlags == kova_before
  other = get_params(CAR.TESLA_MODEL_Y, gen2_fingerprint())
  assert not apply_always_on_lateral(other, True) and not always_on_lateral_enabled(other)


def test_setting_condition_met_on_the_gen2_car():
  class Params:
    def __init__(self, raw):
      self.raw = raw

    def get(self, key):
      return self.raw if key == "CarParams" else None

    def get_bool(self, key):
      return False

  condition = "independentLateralControl"
  cp = get_params(CAR.TESLA_MODEL_Y_HW45, gen2_fingerprint())
  assert native_longitudinal.vehicle_dependency_conditions(Params(cp.to_bytes()))[condition] == "met"
  dashcam = get_params(CAR.TESLA_MODEL_Y, gen2_fingerprint())
  assert native_longitudinal.vehicle_dependency_conditions(Params(dashcam.to_bytes()))[condition] == "unsupported"


# ------------------------------------------------------------------ on: the brake and the stalk keep the steering
def test_setting_definition_unchanged():
  # NOTE 18:28 (janpoo 18:26 '설정의 키는 기존에 쓰던 상시조향의 key 값과 value'): key, values, default, off value, apply policy,
  # control, capabilities, status title, readers and condition stay. NOTE 18:28: 키·값·기본·offValue·적용·칸 꼴 그대로
  from openpilot.kovapilot.config.kova_params import load_bundled_catalog
  setting = {s["key"]: s for s in load_bundled_catalog()["settings"]}["steering.always_on"]
  assert setting["options"] == [0, 1] and setting["defaultValue"] == 0 and setting["offValue"] == 0
  assert setting["applyPolicy"] == "restart" and setting["control"] == "switch" and setting["type"] == "enum"
  assert setting["requiredCapabilities"] == ["alwaysSteering"]
  assert setting["statusTitle"] == {"ko": "항시 조향", "en": "Always-on steering"}
  assert setting["readers"] == ["openpilot.kovapilot.vehicle.always_lateral"]
  assert [d.get("condition") for d in setting["dependencies"]] == ["independentLateralControl"]
  assert setting["optionTitles"] == {"0": {"ko": "끔", "en": "Off"}, "1": {"ko": "켬", "en": "On"}}


def test_setting_off_does_nothing():
  d = Drive(_tesla_cp(always_on=False))
  assert d.tacc_on() == []
  assert d.brake_ends_tacc() == []
  assert not d.rt.engaged and not d.rt.active


def test_brake_keeps_steering_while_held_and_after():
  d = Drive()
  d.tacc_on()
  assert d.brake_ends_tacc() == ON
  assert d.step(EventName.pedalPressed, n=100) == []
  assert d.steering
  assert d.release_brake() == []
  assert d.step(n=300) == []
  assert d.steering


def test_stalk_ending_tacc_keeps_steering():
  d = Drive()
  d.tacc_on()
  d.enabled = False
  assert d.step(EventName.pcmDisable) == ON
  assert d.step(n=100) == []
  assert d.steering


def test_new_tacc_while_steering_alone():
  d = _alone()
  assert d.tacc_on() == []
  assert d.steering
  assert d.brake_ends_tacc() == ON


# ------------------------------------------------------------------ ends: the driver turns it off
@pytest.mark.parametrize("with_tacc", [False, True])
def test_hard_steering_ends_until_tacc_again(with_tacc):
  d = Drive()
  d.tacc_on()
  if not with_tacc:
    d.brake_ends_tacc()
    d.release_brake()
  d.enabled = False  # steerDisengage is a user disable: openpilot is off in this step
  assert d.step(EventName.steerDisengage) == OFF
  assert not d.rt.engaged
  assert d.step(n=100) == []
  assert not d.rt.engaged
  assert d.tacc_on() == []
  assert d.rt.engaged
  assert d.brake_ends_tacc() == ON


def test_steering_pressed_alone_does_not_end():
  # the driver's steering below the override (steerOverride) keeps it, as kova_handover_1201
  d = _alone()
  d.cs.steeringPressed = True
  assert d.step(EventName.steerOverride, n=100) == []
  assert d.steering


@pytest.mark.parametrize("held,tapped", [("brakePressed", "gasPressed"), ("gasPressed", "brakePressed")])
def test_two_pedal_gesture_ends(held, tapped):
  d = _alone()
  setattr(d.cs, held, True)
  assert d.step(n=10) == []
  setattr(d.cs, tapped, True)
  assert d.step(n=5) == []
  assert d.rt.engaged
  setattr(d.cs, tapped, False)  # the tapped pedal comes up while the other is held
  assert d.step() == OFF
  assert not d.rt.engaged
  setattr(d.cs, held, False)
  assert d.step(n=50) == []
  assert not d.rt.engaged


def test_moving_between_pedals_is_not_the_gesture():
  d = _alone()
  # brake, release, gas (launch): never both
  for brake, gas in ((True, False), (False, False), (False, True), (False, False)):
    d.cs.brakePressed, d.cs.gasPressed = brake, gas
    assert d.step(n=10) == []
  # brake held, gas down, then the brake comes up first and the gas later
  d.cs.brakePressed = True
  d.step(n=5)
  d.cs.gasPressed = True
  d.step(n=5)
  d.cs.brakePressed = False
  d.step(n=5)
  d.cs.gasPressed = False
  assert d.step(n=5) == []
  assert d.steering


def test_autosteer_setting_ends_and_blocks_arming():
  d = _alone()
  d.cs.invalidLkasSetting = True
  assert d.step(EventName.invalidLkasSetting) == OFF
  assert not d.rt.engaged
  # while the setting is on nothing arms it (openpilot does not engage either: NO_ENTRY / teslawait B)
  d.enabled = True
  assert d.step(EventName.invalidLkasSetting) == []
  assert not d.rt.engaged
  d.enabled = False
  assert d.step(EventName.invalidLkasSetting, n=50) == []
  assert not d.rt.engaged
  # the setting off and a new TACC: armed
  d.cs.invalidLkasSetting = False
  assert d.step(n=5) == []
  assert d.tacc_on() == []
  assert d.rt.engaged


def test_autosteer_setting_with_tacc_engaged_ends_it_too():
  d = Drive()
  d.tacc_on()
  # the setting turned on during TACC: openpilot lets go (pcmDisable, teslasplit) and always-on lateral turns off with it
  d.cs.invalidLkasSetting = True
  d.enabled = False
  assert d.step(EventName.invalidLkasSetting, EventName.pcmDisable) == OFF
  assert not d.rt.engaged


# ------------------------------------------------------------------ ends: TAKE CONTROL
@pytest.mark.parametrize("event", [EventName.doorOpenDriving, EventName.seatbeltUnlatchedDriving])
def test_door_or_belt_while_driving_ends(event):
  d = _alone()
  assert d.step(event) == TAKE_CONTROL
  assert not d.rt.engaged
  assert d.step(n=20) == []
  assert not d.rt.engaged


def test_door_or_belt_while_driving_with_tacc_disarms_quietly():
  # cruise keeps driving with the warning (janpoo 12/01), always-on lateral is off so the steering ends with TACC
  d = Drive()
  d.tacc_on()
  assert d.step(EventName.seatbeltUnlatchedDriving) == []
  assert not d.rt.engaged
  assert d.brake_ends_tacc() == []
  assert not d.rt.engaged


@pytest.mark.parametrize("gear", ["neutral", "park"])
def test_out_of_drive_fast_ends(gear):
  d = _alone()
  d.cs.gearShifter = gear
  d.cs.vEgo = 3.0
  assert d.step(EventName.wrongGear) == TAKE_CONTROL
  assert not d.rt.engaged
  d.cs.gearShifter = "drive"
  assert d.step(n=20) == []
  assert not d.rt.engaged


@pytest.mark.parametrize("gear,event", [("neutral", EventName.wrongGear), ("park", EventName.wrongGear),
                                        ("reverse", EventName.reverseGear)])
def test_out_of_drive_slow_pauses(gear, event):
  d = _alone()
  d.cs.gearShifter = gear
  d.cs.vEgo = 2.0
  events = (event, EventName.wrongGear) if gear == "reverse" else (event,)
  assert d.step(*events, n=20) == []
  assert d.rt.engaged and d.rt.paused and not d.rt.active
  d.cs.gearShifter = "drive"
  assert d.step(n=5) == []
  assert d.steering


def test_reverse_fast_pauses():
  d = _alone()
  d.cs.gearShifter = "reverse"
  d.cs.vEgo = 3.0
  assert d.step(EventName.reverseGear, EventName.wrongGear, n=10) == []
  assert d.rt.engaged and d.rt.paused


def test_slow_neutral_then_faster_ends():
  d = _alone()
  d.cs.gearShifter = "neutral"
  d.cs.vEgo = 2.0
  assert d.step(EventName.wrongGear, n=10) == []
  assert d.rt.paused
  d.cs.vEgo = 2.5
  assert d.step(EventName.wrongGear) == TAKE_CONTROL
  assert not d.rt.engaged


@pytest.mark.parametrize("event", [EventName.doorOpen, EventName.seatbeltNotLatched])
def test_door_or_belt_while_stopped_pauses(event):
  d = _alone()
  d.cs.standstill = True
  d.cs.vEgo = 0.0
  assert d.step(event, n=20) == []
  assert d.rt.engaged and d.rt.paused
  d.cs.standstill = False
  d.cs.vEgo = 1.0
  assert d.step(n=5) == []
  assert d.steering


def test_faults_and_panda_blocking_end_as_before():
  d = _alone()
  assert d.step(EventName.steerTempUnavailable) == TAKE_CONTROL
  assert not d.rt.engaged
  d = _alone()
  d.panda(100)
  d.panda(100 + 2 * TX_BLOCKED_LIMIT + 10)
  assert d.rt.engaged
  d.panda(100 + 4 * TX_BLOCKED_LIMIT + 20)
  assert not d.rt.engaged


def test_regen_braking_field_not_used_by_this_car_pauses_as_before():
  # the Tesla carstate does not fill regenBraking (always false there); the runtime line is unchanged
  d = _alone()
  d.cs.regenBraking = True
  d.step()
  assert d.rt.engaged and not d.rt.active


# ------------------------------------------------------------------ Hyundai: the same inputs change nothing
def _hyundai_alone():
  d = Drive(_hyundai_cp())
  d.tacc_on()
  assert d.brake_ends_tacc() == ON
  d.release_brake()
  assert d.steering
  return d


def test_hyundai_unchanged_by_the_tesla_ends():
  assert not tesla_always_on_lateral(_hyundai_cp())
  d = _hyundai_alone()
  assert d.step(EventName.steerDisengage, n=5) == []
  d.cs.invalidLkasSetting = True
  assert d.step(EventName.invalidLkasSetting, n=5) == []
  d.cs.invalidLkasSetting = False
  d.cs.brakePressed = True
  d.step(n=3)
  d.cs.gasPressed = True
  d.step(n=3)
  d.cs.gasPressed = False
  assert d.step(n=3) == []
  d.cs.brakePressed = False
  d.step()
  assert d.step(EventName.seatbeltUnlatchedDriving, n=5) == []
  assert d.steering
  d.cs.gearShifter = "neutral"
  d.cs.vEgo = 3.0
  assert d.step(EventName.wrongGear, n=5) == []
  assert d.rt.engaged and d.rt.paused
