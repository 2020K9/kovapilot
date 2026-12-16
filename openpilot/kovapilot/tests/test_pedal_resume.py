"""Pedal resume: re-engage on the driver's brake release or accelerator press (janpoo 11/27 19:19
option 2; accelerator press instead of release 11/27 21:35), and also on the accelerator release
without the 30 km/h floor (janpoo 11/28).

Start conditions follow carrot's automatic cruise start for those pedal moments; panda allows controls
on the same moments (opendbc ALT_EXP_PEDAL_RESUME)."""
from types import SimpleNamespace

import pytest
from opendbc.car.hyundai.values import HyundaiFlags
from opendbc.car.structs import car
from opendbc.safety import ALTERNATIVE_EXPERIENCE

from openpilot.cereal import custom, log
from openpilot.kovapilot.config import auto_engage_settings
from openpilot.kovapilot.config.kova_params import AUTO_CRUISE_KEY
from openpilot.kovapilot.engagement.pedal_resume import PedalResume, PedalResumeInputs
from openpilot.kovapilot.tests.test_auto_engage import Inputs, SelfdriveStep
from openpilot.kovapilot.vehicle.pedal_resume import apply_pedal_resume, pedal_resume_enabled
from openpilot.selfdrive.selfdrived.events import ET, EVENTS, AudibleAlert
from openpilot.selfdrive.selfdrived.state import State
# KOVA kova_adrvonly2_1210 (proposed): the KOVA flags are in CarParams.kovaFlags
from openpilot.kovapilot.tests.kova_flags_compat_1210 import kova_split

ButtonType = car.CarState.ButtonEvent.Type
FRAME_NS = 10_000_000
# the tests below start well after the start-up (before janpoo 11/30 09:01 pedal resume waited 20 s after Drive)
SETTLE_NS = 20_000_000_000


class Driver:
  def __init__(self, **kwargs):
    self.policy = PedalResume()
    self.now = 0
    self.values = {"enabled": False, "driving": True, "cruise_available": True, "brake_pressed": False, "gas_pressed": False,
                       "v_ego": 15.0, "v_ego_cluster": 15.0, "a_ego": 0.0, "steering_angle_deg": 0.0, "blinker": False, "hold": False,
                       "cancel_pressed": False, "set_resume_released": False, "lead_distance": 0.0,
                       "disengage_on_accelerator": False, "authority": True, "entry_ok": True}
    self.values.update(kwargs)
    self.step()
    self.now += SETTLE_NS

  def step(self, **kwargs):
    self.now += FRAME_NS
    values = {**self.values, **kwargs}
    return self.policy.update(PedalResumeInputs(now_ns=self.now, **values))

  def hold(self, frames, **kwargs):
    return [self.step(**kwargs) for _ in range(frames)]

  def brake_tap(self, **kwargs):
    assert not any(self.hold(50, brake_pressed=True, **kwargs))
    return self.step(**kwargs)

  def gas_release(self, frames=100, **kwargs):
    assert not any(self.hold(frames, gas_pressed=True, **kwargs))
    return self.step(**kwargs)

  def gas_press(self, **kwargs):
    return self.step(gas_pressed=True, **kwargs)


def test_brake_release_while_moving_resumes():
  assert Driver().brake_tap()


def test_brake_release_at_standstill_needs_a_close_lead_and_straight_wheel():
  stopped = {"v_ego": 0.0, "v_ego_cluster": 0.0}
  assert not Driver(**stopped).brake_tap()
  assert Driver(**stopped, lead_distance=12.0).brake_tap()
  assert not Driver(**stopped, lead_distance=25.0).brake_tap()
  assert not Driver(**stopped, lead_distance=12.0, steering_angle_deg=25.0).brake_tap()


def test_accelerator_press_resumes_at_any_speed():
  # janpoo 11/28: no 30 km/h floor
  assert Driver(v_ego=30 / 3.6, v_ego_cluster=30 / 3.6).gas_press()
  assert Driver(v_ego=20 / 3.6, v_ego_cluster=20 / 3.6).gas_press()
  # a lead too close for the speed blocks it
  assert not Driver(lead_distance=8.0).gas_press()
  assert not Driver(disengage_on_accelerator=True).gas_press()


def test_accelerator_press_engages_while_still_pressed():
  driver = Driver(authority=False)
  assert not driver.gas_press()
  assert driver.step(gas_pressed=True, authority=True)


def test_accelerator_release_with_the_turn_signal_still_on_does_not_resume():
  # Intent changed (kova_blinkerresume_1204, janpoo 12/04 20:46 "깜빡이가 켜져있을 때 제한 되는 조건만 우선 빼면"): before, the
  # press with the turn signal on did not start and neither did the release with the signal still on; now both start
  driver = Driver(v_ego=40 / 3.6, v_ego_cluster=40 / 3.6)
  assert driver.gas_press(blinker=True)
  assert not any(driver.hold(100, gas_pressed=True, blinker=True))
  assert driver.step(blinker=True)
  assert not any(driver.hold(60))


def test_accelerator_tap_starts_at_the_press():
  # a tap starts at the press, at any speed
  assert Driver(v_ego=0.0, v_ego_cluster=0.0).gas_press()
  assert Driver(v_ego=20 / 3.6, v_ego_cluster=20 / 3.6).gas_press()
  driver = Driver(v_ego=40 / 3.6, v_ego_cluster=40 / 3.6)
  assert driver.gas_press()
  assert not any(driver.hold(10, enabled=True))


@pytest.mark.parametrize("block", [
  {"blinker": True}, {"hold": True}, {"steering_angle_deg": 70.0}, {"steering_angle_deg": -75.0},
  {"cruise_available": False}, {"enabled": True},
])
def test_blocks(block):
  if block == {"blinker": True}:
    # Intent changed (kova_brakeblinker_1204, janpoo 12/04 22:32 "브레이크를 뗄 때도 깜빡이랑 상관없이 악셀과 동일하게"): the
    # turn signal no longer blocks the brake release either (before: no start)
    assert Driver(**block).brake_tap()
    # Intent changed (kova_blinkerresume_1204, janpoo 12/04 20:46): the accelerator press and its release start (before:
    # gas_release below, no start at either)
    driver = Driver(**block, v_ego=40 / 3.6, v_ego_cluster=40 / 3.6)
    assert driver.gas_press()
    assert not any(driver.hold(99, gas_pressed=True))
    assert driver.step()
    return
  assert not Driver(**block).brake_tap()
  assert not Driver(**block, v_ego=40 / 3.6, v_ego_cluster=40 / 3.6).gas_release()


def test_not_in_drive_and_not_before_comma_is_ready():
  # Intent changed (janpoo 11/30 09:01 "D 넣고 20초 지나기 전은 준비중 메시지가 끝날 때부터는 켜지는것으로"): before,
  # nothing started for 20 s after entering Drive; now right after Drive once comma is ready, never before it.
  # (janpoo 12/07 19:13 A: the 20 s in Drive is back as the runtime's drive_wait input, test_drive_start_wait_1207.py)
  driver = Driver(driving=False)
  assert not driver.brake_tap()
  assert not driver.gas_release(frames=20)
  driver.values["driving"] = True
  driver.values["comma_ready"] = False
  driver.step()
  assert not driver.brake_tap()
  assert not driver.gas_release(frames=20)
  assert not driver.gas_press()
  driver.step()
  driver.values["comma_ready"] = True
  assert driver.brake_tap()


def test_right_after_entering_drive_once_comma_is_ready():
  # this unit without drive_wait; since janpoo 12/07 19:13 A the runtime adds the 20 s in Drive (test_drive_start_wait_1207.py)
  driver = Driver(driving=False)
  driver.values["driving"] = True
  driver.step()
  assert driver.brake_tap()
  driver = Driver(driving=False, v_ego=40 / 3.6, v_ego_cluster=40 / 3.6)
  driver.values["driving"] = True
  driver.step()
  assert driver.gas_press()


def test_cancel_blocks_until_set_or_resume():
  driver = Driver()
  assert not driver.step(cancel_pressed=True)
  assert not driver.brake_tap()
  assert not driver.gas_release(frames=20)
  assert not driver.step(set_resume_released=True)
  assert driver.brake_tap()


def test_waits_for_panda_authority_briefly():
  driver = Driver(authority=False)
  assert not driver.brake_tap()
  assert driver.step(authority=True)

  driver = Driver(authority=False)
  assert not driver.brake_tap()
  driver.hold(50)
  assert not driver.step(authority=True)


def test_entry_checks_and_brake_cancel_the_pending_start():
  driver = Driver(entry_ok=False)
  assert not driver.brake_tap()
  assert not any(driver.hold(60))

  driver = Driver(authority=False)
  assert not driver.brake_tap()
  assert not driver.step(brake_pressed=True)
  assert not driver.step(brake_pressed=True, authority=True)


def test_accelerator_held_while_braking_hard_blocks_for_5_seconds():
  driver = Driver()
  # a turn signal keeps the press itself from starting; the release after it is blocked as well
  assert not any(driver.hold(60, gas_pressed=True, brake_pressed=True, a_ego=-1.0, blinker=True, v_ego=20 / 3.6,
                             v_ego_cluster=20 / 3.6))
  assert not driver.step()
  assert not driver.brake_tap()
  driver.hold(500)
  assert driver.brake_tap()


def _cp(**kwargs):
  values = {"brand": "hyundai", "flags": int(HyundaiFlags.CANFD), "openpilotLongitudinalControl": True,
                "safetyConfigs": [{"safetyModel": "hyundaiCanfd", "safetyParam": 1}]}
  values.update(kwargs)
  return car.CarParams.new_message(**kova_split(values))  # old bit places in the flags of other tests


def test_panda_flag_only_for_hyundai_canfd_openpilot_longitudinal():
  for cp, expected in (
    (_cp(), True),
    (_cp(openpilotLongitudinalControl=False), False),
    (_cp(pcmCruise=True), False),
    (_cp(flags=0, safetyConfigs=[{"safetyModel": "hyundai"}]), False),
    (_cp(brand="toyota"), False),
    (_cp(passive=True), False),
  ):
    builder = cp.as_builder() if hasattr(cp, "as_builder") else cp
    assert apply_pedal_resume(builder, True) == expected
    assert pedal_resume_enabled(builder) == expected
    assert not apply_pedal_resume(builder, False)
    assert not pedal_resume_enabled(builder)


def _canfd_runtime(monkeypatch, tmp_path, *, pedal=True):
  monkeypatch.setattr(auto_engage_settings, "status_path", lambda: tmp_path / "auto-engage.json")
  alt = ALTERNATIVE_EXPERIENCE.PEDAL_RESUME if pedal else 0
  cp = _cp(alternativeExperience=alt)
  params = SimpleNamespace(get=lambda key, **kwargs: 40 if key == "InitialCruiseSpeedKph" else {
    "schemaVersion": 1, "revision": 0, "values": {AUTO_CRUISE_KEY: 1},
  })
  sm = Inputs(
    deviceState=log.DeviceState.new_message(started=True, startedMonoTime=1_000_000_000),
    pandaStates=[log.PandaState.new_message(safetyModel="hyundaiCanfd", safetyParam=1, controlsAllowed=True,
                                            alternativeExperience=alt)],
    driverMonitoringState=log.DriverMonitoringState.new_message(),
    kovaDriverMonitoring=custom.KovaDriverMonitoring.new_message(),
    longitudinalPlan=log.LongitudinalPlan.new_message(),
    carControl=car.CarControl.new_message(),
    modelV2=log.ModelDataV2.new_message(),
    radarState=log.RadarState.new_message(),
  )
  sm.valid = dict.fromkeys(sm, True)
  sm.alive = dict.fromkeys(sm, True)
  sm.logMonoTime = {}
  runtime = SelfdriveStep(monkeypatch, cp, params, sm)
  runtime.sd.disengage_on_accelerator = False
  runtime.cs.gearShifter = "drive"
  runtime.cs.standstill = False
  runtime.cs.vEgo = runtime.cs.vEgoCluster = 20.0
  for _ in range(int(SETTLE_NS / 100_000_000) + 1):
    assert not runtime.step()
  return runtime


def _main_and_brake(runtime):
  # the main button no longer blocks the start; brake press disengages
  runtime.cs.buttonEvents = [car.CarState.ButtonEvent(type=ButtonType.mainCruise, pressed=True)]
  assert not runtime.step()
  runtime.cs.buttonEvents = []
  assert runtime.step(log.OnroadEvent.EventName.buttonEnable)
  runtime.cs.brakePressed = True
  assert not runtime.step(log.OnroadEvent.EventName.pedalPressed)
  runtime.cs.brakePressed = False


def test_runtime_brake_release_reengages_after_main_button(monkeypatch, tmp_path):
  runtime = _canfd_runtime(monkeypatch, tmp_path)
  _main_and_brake(runtime)
  assert runtime.step()
  # cancel blocks the next pedal start until SET/RES
  runtime.cs.buttonEvents = [car.CarState.ButtonEvent(type=ButtonType.cancel, pressed=True)]
  assert not runtime.step(log.OnroadEvent.EventName.buttonCancel)
  runtime.cs.buttonEvents = []
  runtime.cs.brakePressed = True
  assert not runtime.step()
  runtime.cs.brakePressed = False
  for _ in range(10):
    assert not runtime.step()
  assert auto_engage_settings.read_auto_engage_status()["longitudinal"] == "manualRequired"


def test_runtime_without_panda_flag_keeps_manual_reengagement(monkeypatch, tmp_path):
  runtime = _canfd_runtime(monkeypatch, tmp_path, pedal=False)
  _main_and_brake(runtime)
  for _ in range(10):
    assert not runtime.step()
  assert auto_engage_settings.read_auto_engage_status()["longitudinal"] == "manualRequired"


def test_runtime_waiting_status_while_pedal_resume_is_armed(monkeypatch, tmp_path):
  runtime = _canfd_runtime(monkeypatch, tmp_path)
  _main_and_brake(runtime)
  runtime.cs.vEgo = runtime.cs.vEgoCluster = 0.0
  runtime.cs.standstill = True
  runtime.cs.brakePressed = True
  assert not runtime.step()
  runtime.cs.brakePressed = False
  for _ in range(10):
    assert not runtime.step()
  assert auto_engage_settings.read_auto_engage_status()["longitudinal"] == "waiting"


def _gas_override_events(runtime):
  # the gas part of selfdrived.update_events: car_events adds gasPressedOverride while pressed, and the
  # rising edge adds pedalPressed only when the accelerator disengages
  def update_events(CS):
    if CS.gasPressed:
      runtime.sd.events.add(log.OnroadEvent.EventName.gasPressedOverride)
    if CS.gasPressed and not runtime.gas_prev and runtime.sd.disengage_on_accelerator:
      runtime.sd.events.add(log.OnroadEvent.EventName.pedalPressed)
    runtime.gas_prev = CS.gasPressed
  runtime.gas_prev = False
  runtime.sd.update_events = update_events


def _disengaged_by_brake_without_start(runtime):
  _main_and_brake(runtime)
  # the brake is released with the wheel at 75 degrees, so the brake release does not start (kova_brakeblinker_1204:
  # before, a turn signal on kept it from starting; it no longer does)
  runtime.cs.steeringAngleDeg = 75.0
  assert not runtime.step()
  runtime.cs.steeringAngleDeg = 0.0
  for _ in range(5):
    assert not runtime.step()


DISABLE_TYPES = (ET.NO_ENTRY, ET.USER_DISABLE, ET.IMMEDIATE_DISABLE, ET.SOFT_DISABLE)


def test_runtime_accelerator_press_engages_into_override_without_alert(monkeypatch, tmp_path):
  runtime = _canfd_runtime(monkeypatch, tmp_path)
  _gas_override_events(runtime)
  _disengaged_by_brake_without_start(runtime)
  runtime.cs.gasPressed = True
  assert runtime.step()
  machine = runtime.sd.state_machine
  assert machine.state == State.overriding
  assert ET.ENABLE in machine.current_alert_types
  assert not any(t in machine.current_alert_types for t in DISABLE_TYPES)
  # held: stays engaged in the accelerator override, whose alert is silent and hidden
  for _ in range(30):
    assert runtime.step()
    assert machine.state == State.overriding
    assert not any(t in machine.current_alert_types for t in DISABLE_TYPES)
  override = EVENTS[log.OnroadEvent.EventName.gasPressedOverride][ET.OVERRIDE_LONGITUDINAL]
  assert override.audible_alert == AudibleAlert.none
  assert override.alert_size == log.SelfdriveState.AlertSize.none
  # released: openpilot takes the longitudinal control
  runtime.cs.gasPressed = False
  assert runtime.step()
  assert machine.state == State.enabled


def test_runtime_accelerator_press_does_not_engage_when_it_disengages(monkeypatch, tmp_path):
  runtime = _canfd_runtime(monkeypatch, tmp_path)
  _gas_override_events(runtime)
  _disengaged_by_brake_without_start(runtime)
  runtime.sd.disengage_on_accelerator = True
  runtime.cs.gasPressed = True
  for _ in range(10):
    assert not runtime.step()
  runtime.cs.gasPressed = False
  for _ in range(10):
    assert not runtime.step()


def test_slowing_with_a_light_accelerator_does_not_block():
  # kova_drive2_1201 000007c3 16:38:31-16:38:35.58: the car slowed with the accelerator held and no brake; the next
  # accelerator press with every start condition met started nothing (panda allowed controls)
  driver = Driver()
  slow = {"v_ego": 14 / 3.6, "v_ego_cluster": 14 / 3.6}
  # a lead too close for the speed keeps the press and its release from starting (kova_blinkerresume_1204: before, the
  # turn signal did, as at 16:38:31 with the wheel turning; it no longer blocks the accelerator)
  assert not any(driver.hold(60, gas_pressed=True, lead_distance=2.0, a_ego=-1.0, **slow))
  assert not any(driver.hold(50, lead_distance=2.0, **slow))
  assert not any(driver.hold(10, **slow))
  assert driver.gas_press(**slow)
