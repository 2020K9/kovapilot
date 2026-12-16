"""Automatic cruise with stock longitudinal (engagement.auto_cruise, janpoo 11/29).

card sets ALT_EXP_STOCK_AUTO_CRUISE for Hyundai/Kia CAN-FD angle steering with stock longitudinal; the car controller
presses SET towards the camera (opendbc stock_auto_cruise.py, tested there with panda). selfdrived only reports the
status and never requests an openpilot engagement for it; card stops the presses at once when the setting is turned off.

순정 종방향 자동 크루즈: 판다 플래그·상태 표시·설정 끄면 바로 멈춤.
"""
from types import SimpleNamespace

from opendbc.car.hyundai.interface import CarInterface
from opendbc.car.hyundai.tests.test_canfd_angle_capability import angle_fingerprint
from opendbc.car.hyundai.values import CAR, HyundaiFlags
from opendbc.car.structs import car
from opendbc.safety import ALTERNATIVE_EXPERIENCE

from openpilot.cereal import custom, log
from openpilot.kovapilot.config import auto_engage_settings
from openpilot.kovapilot.config.kova_params import AUTO_CRUISE_KEY
from openpilot.kovapilot.tests.test_auto_engage import Inputs, SelfdriveStep
from openpilot.kovapilot.vehicle.stock_auto_cruise import apply_stock_auto_cruise
from openpilot.selfdrive.car import card
# KOVA kova_adrvonly2_1210 (proposed): the KOVA flags are in CarParams.kovaFlags
from opendbc.car.hyundai.values import HyundaiKovaFlags
from openpilot.kovapilot.tests.kova_flags_compat_1210 import KOVA_OLD_CANFD_ANGLE_STEERING, kova_flags_kw

EventName = log.OnroadEvent.EventName
ANGLE_FLAGS = HyundaiFlags.CANFD | HyundaiFlags.CANFD_CAMERA_SCC | KOVA_OLD_CANFD_ANGLE_STEERING


def _params(requested):
  return SimpleNamespace(get=lambda key, **kwargs: 40 if key == "InitialCruiseSpeedKph" else {
    "schemaVersion": 1, "revision": 0, "values": {AUTO_CRUISE_KEY: int(requested)},
  })


def test_flag_only_for_angle_steering_stock_longitudinal():
  CP = CarInterface.get_params(CAR.HYUNDAI_IONIQ_9, angle_fingerprint(), [], False, False, False)
  assert apply_stock_auto_cruise(CP, True)
  assert CP.alternativeExperience & ALTERNATIVE_EXPERIENCE.STOCK_AUTO_CRUISE
  assert not apply_stock_auto_cruise(CP, False)
  assert not CP.alternativeExperience & ALTERNATIVE_EXPERIENCE.STOCK_AUTO_CRUISE
  CP = CarInterface.get_params(CAR.HYUNDAI_IONIQ_9, angle_fingerprint(), [], True, False, False)
  assert not apply_stock_auto_cruise(CP, True)  # openpilot longitudinal: openpilot engages itself (pedal resume)
  CP = CarInterface.get_params(CAR.HYUNDAI_IONIQ_9, angle_fingerprint(), [], False, False, False)
  CP.passive = True
  assert not apply_stock_auto_cruise(CP, True)
  CP = CarInterface.get_params(CAR.HYUNDAI_IONIQ_5, angle_fingerprint(), [], False, False, False)
  if not CP.kovaFlags & HyundaiKovaFlags.CANFD_ANGLE_STEERING:
    assert not apply_stock_auto_cruise(CP, True)


def _stock_runtime(monkeypatch, tmp_path, requested=True, flag=True):
  monkeypatch.setattr(auto_engage_settings, "status_path", lambda: tmp_path / "auto-cruise.json")
  cp = car.CarParams.new_message(brand="hyundai", **kova_flags_kw(int(ANGLE_FLAGS)), pcmCruise=True, openpilotLongitudinalControl=False,
                                alternativeExperience=ALTERNATIVE_EXPERIENCE.STOCK_AUTO_CRUISE if flag else 0,
                                safetyConfigs=[{"safetyModel": "hyundaiCanfd", "safetyParam": 1}])
  sm = Inputs(
    deviceState=log.DeviceState.new_message(started=True, startedMonoTime=1_000_000_000),
    pandaStates=[log.PandaState.new_message(safetyModel="hyundaiCanfd", safetyParam=1, controlsAllowed=True)],
    driverMonitoringState=log.DriverMonitoringState.new_message(),
    kovaDriverMonitoring=custom.KovaDriverMonitoring.new_message(),
    longitudinalPlan=log.LongitudinalPlan.new_message(),
    carControl=car.CarControl.new_message(),
    modelV2=log.ModelDataV2.new_message(),
  )
  sm.valid = dict.fromkeys(sm, True)
  sm.alive = dict.fromkeys(sm, True)
  sm.logMonoTime = {}
  return SelfdriveStep(monkeypatch, cp, _params(requested), sm)


def test_stock_status_and_no_openpilot_request(monkeypatch, tmp_path):
  runtime = _stock_runtime(monkeypatch, tmp_path)
  assert runtime.sd.auto_engage.stock and not runtime.sd.auto_engage.supported
  runtime.depart()
  for _ in range(20):
    assert not runtime.step()  # the stock cruise is turned on by the car controller, never by a buttonEnable here
  status = auto_engage_settings.read_auto_engage_status()
  assert (status["lateral"], status["longitudinal"]) == ("waiting", "waiting")
  runtime.sd.sm["carControl"].latActive = True
  assert runtime.step(EventName.pcmEnable)  # the stock cruise turned on: openpilot engages as usual
  assert runtime.step()  # the status follows in the next step (published before the state machine)
  status = auto_engage_settings.read_auto_engage_status()
  assert (status["lateral"], status["longitudinal"]) == ("active", "active")


def test_stock_status_off_and_unsupported(monkeypatch, tmp_path):
  runtime = _stock_runtime(monkeypatch, tmp_path, requested=False)
  runtime.step()
  assert auto_engage_settings.read_auto_engage_status()["longitudinal"] == "off"
  runtime = _stock_runtime(monkeypatch, tmp_path, flag=False)
  runtime.step()
  assert auto_engage_settings.read_auto_engage_status()["longitudinal"] == "unsupported"


def test_card_stops_the_presses_at_once(monkeypatch):
  controller = SimpleNamespace(stock_auto_cruise_allowed=True)
  c = object.__new__(card.Car)
  c.CI = SimpleNamespace(CC=controller)
  for requested, disengage_on_accelerator, allowed in ((True, False, True), (False, False, False), (True, True, False)):
    c.params = _params(requested)
    c.cruise_sync_settings = (False, False, disengage_on_accelerator)
    c._update_stock_auto_cruise()
    assert controller.stock_auto_cruise_allowed is allowed
  c.CI = SimpleNamespace(CC=SimpleNamespace())  # other controllers have no such attribute
  c._update_stock_auto_cruise()
  assert not hasattr(c.CI.CC, "stock_auto_cruise_allowed")
