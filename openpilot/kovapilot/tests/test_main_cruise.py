"""MAIN start (janpoo 11/29 19:50): with the automatic cruise on, the driver MAIN press alone turns openpilot cruise on with
the set speed at the current speed (Hyundai CAN FD angle steering, openpilot longitudinal). Panda allows the same press
(opendbc ALT_EXP_PEDAL_RESUME with angle steering)."""
from types import SimpleNamespace

import pytest
from opendbc.car.hyundai.values import HyundaiFlags
from opendbc.car.structs import car
from opendbc.safety import ALTERNATIVE_EXPERIENCE

from openpilot.cereal import custom, log
from openpilot.common.constants import CV
from openpilot.kovapilot.config import auto_engage_settings
from openpilot.kovapilot.config.kova_params import AUTO_CRUISE_KEY
from openpilot.kovapilot.engagement.main_cruise import AUTHORITY_WAIT_NS, MainCruiseInputs, MainCruiseStart
from openpilot.kovapilot.tests.test_auto_engage import Inputs, SelfdriveStep
from openpilot.selfdrive.car.cruise import V_CRUISE_INITIAL, VCruiseHelper
# KOVA kova_adrvonly2_1210 (proposed): the KOVA flags are in CarParams.kovaFlags
from openpilot.kovapilot.tests.kova_flags_compat_1210 import KOVA_OLD_CANFD_ANGLE_STEERING, KOVA_OLD_CANFD_LONGITUDINAL_CANDIDATE, kova_flags_kw

ButtonType = car.CarState.ButtonEvent.Type
FRAME_NS = 10_000_000
# driving in Drive well after the departure and after comma got ready (carrot used 20 s after Drive)
SETTLE_NS = 21_000_000_000
IONIQ9_FLAGS = int(HyundaiFlags.CANFD | HyundaiFlags.CANFD_CAMERA_SCC | KOVA_OLD_CANFD_ANGLE_STEERING |
                   KOVA_OLD_CANFD_LONGITUDINAL_CANDIDATE)


class Driver:
  def __init__(self, **kwargs):
    self.policy = MainCruiseStart()
    self.now = 0
    self.values = {"enabled": False, "driving": True, "cruise_available": True, "brake_pressed": False, "hold": False,
                   "main_pressed": False, "main_released": False, "other_button": False, "authority": True, "entry_ok": True,
                   "comma_ready": True}
    self.values.update(kwargs)

  def step(self, **kwargs):
    self.now += FRAME_NS
    return self.policy.update(MainCruiseInputs(now_ns=self.now, **{**self.values, **kwargs}))

  def press(self, frames=6, at_press=None, during=None, at_release=None):
    out = [self.step(main_pressed=True, **(at_press or {}))]
    out += [self.step(**(during or {})) for _ in range(frames - 1)]
    out.append(self.step(main_released=True, **(at_release or {})))
    return out


def test_press_turning_the_cruise_on_starts_at_the_release():
  d = Driver()
  out = d.press()
  assert out[-1] and not any(out[:-1])
  assert not d.step()  # once


def test_press_turning_the_cruise_off_does_not_start():
  # carstate made the cruise unavailable at the press (the press turned the openpilot MAIN off: standby or engaged)
  d = Driver()
  assert not any(d.press(at_press={"cruise_available": False}))
  assert not d.policy.on_event
  assert not any(d.step() for _ in range(100))


def test_engaged_press_does_not_start():
  d = Driver(enabled=True)
  assert not any(d.press())


@pytest.mark.parametrize("block", [
  {"other_button": True}, {"brake_pressed": True}, {"hold": True}, {"driving": False}, {"cruise_available": False},
])
def test_blocks_at_release(block):
  d = Driver()
  assert not any(d.press(at_release=block))
  assert not any(d.step() for _ in range(100))


def test_other_button_during_press_cancels():
  d = Driver()
  assert not any(d.press(during={"other_button": True}))
  assert not any(d.step() for _ in range(100))


def test_waits_for_panda_authority_and_entry_briefly():
  for missing in ("authority", "entry_ok", "comma_ready"):
    d = Driver()
    assert not any(d.press(at_release={missing: False}))
    assert d.step()
    d = Driver()
    assert not any(d.press(at_release={missing: False}))
    frames = AUTHORITY_WAIT_NS // FRAME_NS
    assert not any(d.step(**{missing: False}) for _ in range(frames))
    assert not d.step()


def test_brake_while_waiting_cancels():
  d = Driver()
  assert not any(d.press(at_release={"authority": False}))
  assert not d.step(brake_pressed=True, authority=False)
  assert not any(d.step() for _ in range(100))


def test_set_speed_starts_at_the_current_speed_like_set():
  cp = car.CarParams.new_message(openpilotLongitudinalControl=True, pcmCruise=False)
  for kph, expected in ((0.0, V_CRUISE_INITIAL), (20.0, V_CRUISE_INITIAL), (57.4, 57), (57.6, 58), (101.0, 101)):
    helper = VCruiseHelper(cp)
    cs = car.CarState.new_message(vEgo=kph * CV.KPH_TO_MS, vEgoCluster=kph * CV.KPH_TO_MS, cruiseState={"available": True},
                                  buttonEvents=[{"type": ButtonType.mainCruise, "pressed": False}])
    helper.initialize_v_cruise(cs, V_CRUISE_INITIAL)
    assert helper.v_cruise_kph == expected, kph


def _ioniq9_runtime(monkeypatch, tmp_path, *, requested=True, pedal=True, flags=IONIQ9_FLAGS):
  monkeypatch.setattr(auto_engage_settings, "status_path", lambda: tmp_path / "auto-engage.json")
  alt = ALTERNATIVE_EXPERIENCE.PEDAL_RESUME if pedal else 0
  cp = car.CarParams.new_message(brand="hyundai", **kova_flags_kw(flags), openpilotLongitudinalControl=True, alternativeExperience=alt,
                                 safetyConfigs=[{"safetyModel": "hyundaiCanfd", "safetyParam": 1}])
  params = SimpleNamespace(get=lambda key, **kwargs: 40 if key == "InitialCruiseSpeedKph" else {
    "schemaVersion": 1, "revision": 0, "values": {AUTO_CRUISE_KEY: int(requested)},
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
  # driving in Drive well after the departure (no pedal moment)
  runtime.cs.gearShifter = "drive"
  runtime.cs.standstill = False
  runtime.cs.vEgo = runtime.cs.vEgoCluster = 20.0
  for _ in range(int(SETTLE_NS / 100_000_000) + 1):
    assert not runtime.step()
  return runtime


def _main_press(runtime, *, available=True):
  runtime.cs.cruiseState.available = available
  runtime.cs.buttonEvents = [car.CarState.ButtonEvent(type=ButtonType.mainCruise, pressed=True)]
  pressed = runtime.step()
  runtime.cs.buttonEvents = [car.CarState.ButtonEvent(type=ButtonType.mainCruise, pressed=False)]
  released = runtime.step()
  runtime.cs.buttonEvents = []
  return pressed, released


def test_runtime_main_press_engages(monkeypatch, tmp_path):
  runtime = _ioniq9_runtime(monkeypatch, tmp_path)
  assert _main_press(runtime) == (False, True)
  assert runtime.step()
  # the MAIN on press did not lock the automatic cruise as a driver cruise off
  assert not runtime.sd.auto_engage.policy.driver_locked


def test_runtime_main_off_press_does_not_engage(monkeypatch, tmp_path):
  runtime = _ioniq9_runtime(monkeypatch, tmp_path)
  assert _main_press(runtime, available=False) == (False, False)
  for _ in range(10):
    assert not runtime.step()
  # still the driver turning the cruise off on purpose
  assert runtime.sd.auto_engage.policy.driver_locked


def test_runtime_main_press_without_panda_authority_does_not_engage(monkeypatch, tmp_path):
  runtime = _ioniq9_runtime(monkeypatch, tmp_path)
  runtime.sd.sm["pandaStates"][0].controlsAllowed = False
  assert _main_press(runtime) == (False, False)
  for _ in range(10):
    assert not runtime.step()


def test_runtime_main_press_needs_drive(monkeypatch, tmp_path):
  for gear in ("park", "neutral", "reverse"):
    runtime = _ioniq9_runtime(monkeypatch, tmp_path)
    runtime.cs.gearShifter = gear
    assert _main_press(runtime) == (False, False)
    for _ in range(10):
      assert not runtime.step()


def test_runtime_main_press_with_brake_does_not_engage(monkeypatch, tmp_path):
  runtime = _ioniq9_runtime(monkeypatch, tmp_path)
  runtime.cs.brakePressed = True
  assert _main_press(runtime) == (False, False)
  for _ in range(4):
    assert not runtime.step()


@pytest.mark.parametrize("setup", ["setting_off", "no_panda_flag", "not_angle_steering"])
def test_runtime_main_press_unchanged_without_the_feature(monkeypatch, tmp_path, setup):
  # the automatic cruise setting off, its panda flag off, or another car: a MAIN press still needs SET (unchanged)
  runtime = _ioniq9_runtime(monkeypatch, tmp_path, requested=setup != "setting_off", pedal=setup != "no_panda_flag",
                            flags=int(HyundaiFlags.CANFD) if setup == "not_angle_steering" else IONIQ9_FLAGS)
  assert runtime.sd.auto_engage.main is None or setup == "setting_off"
  assert _main_press(runtime) == (False, False)
  for _ in range(10):
    assert not runtime.step()


def test_runtime_engaged_main_press_disengages_and_does_not_restart(monkeypatch, tmp_path):
  runtime = _ioniq9_runtime(monkeypatch, tmp_path)
  assert _main_press(runtime) == (False, True)
  # engaged: carstate makes the cruise unavailable at the next MAIN press (MAIN off), selfdrived disengages on it
  runtime.cs.cruiseState.available = False
  runtime.cs.buttonEvents = [car.CarState.ButtonEvent(type=ButtonType.mainCruise, pressed=True)]
  assert not runtime.step(log.OnroadEvent.EventName.wrongCarMode)
  runtime.cs.buttonEvents = [car.CarState.ButtonEvent(type=ButtonType.mainCruise, pressed=False)]
  assert not runtime.step(log.OnroadEvent.EventName.wrongCarMode)
  runtime.cs.buttonEvents = []
  for _ in range(10):
    assert not runtime.step()
  # the next MAIN press turns it on again
  assert _main_press(runtime) == (False, True)


def test_runtime_main_press_while_getting_ready_does_not_engage(monkeypatch, tmp_path):
  # comma still getting ready (CommaStartUp): the MAIN press only turns the MAIN on, no start
  runtime = _ioniq9_runtime(monkeypatch, tmp_path)
  runtime.sd.auto_engage.startup.ready = False
  runtime.sd.auto_engage.startup.update = lambda *args, **kwargs: None
  assert _main_press(runtime) == (False, False)
  for _ in range(10):
    assert not runtime.step()


def test_runtime_main_press_after_toggle_off_engages(monkeypatch, tmp_path):
  # carstate toggle (driver_main_off): from standby the first press turns the MAIN off (no start, a driver cruise off),
  # the next one turns it on and starts at its release
  runtime = _ioniq9_runtime(monkeypatch, tmp_path)
  assert _main_press(runtime, available=False) == (False, False)
  for _ in range(10):
    assert not runtime.step()
  assert _main_press(runtime) == (False, True)
