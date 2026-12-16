"""KOVA kova_canmain2_1210 (janpoo 12/10 09:29 '자동크루즈나 항시조향에 따라, 종방향이랑은 상관 없잖아', 09:42 '진행하고 완료되면 master
release에 병합해줘' ①A·②A): on a Hyundai/Kia CAN car with openpilot longitudinal the cruise MAIN is the steering switch too and its start
comes from the settings only.

card sets HYUNDAI_CAN_MAIN_STEER on these cars and PEDAL_RESUME with the automatic cruise (before it). Both settings off: the MAIN
starts off, the driver MAIN steers at once. A setting on: the MAIN starts on (ours) and steers from the first accelerator press or
release 20 s into Drive (1 B), at once with SET or the MAIN turned off and on; the MAIN off ends steering and cruise with the small
alert; the MAIN off with SET does nothing (1 A); the cruise ended by the brake or CANCEL keeps the steering; P, R and N pause and
Drive resumes; the automatic cruise by the CAN FD openpilot longitudinal rules (2 A: Park seen, 20 s in Drive, the accelerator
moment, the wheel below 70 degrees, the driver's MAIN locks it, only with the MAIN on); the link shows it supported; stock
longitudinal CAN and CAN FD as before.
KOVA kova_canmain2_1210: openpilot 종방향 CAN MAIN 새 시험(card 비트·설정으로만 시작·운전자/콤마 MAIN·①A·②A 자동 크루즈 장면·링크·
순정 종방향 CAN·CAN FD 그대로).
"""
import json
import os
from types import SimpleNamespace

from opendbc.car.hyundai.can_oplong_main import MAIN_REON_HOLDOFF_FRAMES
from opendbc.car.hyundai.values import HyundaiFlags
from opendbc.car.structs import car
from opendbc.safety import ALTERNATIVE_EXPERIENCE as AE
from openpilot.cereal import custom, log
from openpilot.kovapilot.bridges import always_lateral_runtime as alr
from openpilot.kovapilot.bridges.always_lateral_runtime import AlwaysLateralRuntime
from openpilot.kovapilot.config import auto_engage_settings
from openpilot.kovapilot.config.kova_params import AUTO_CRUISE_KEY
from openpilot.kovapilot.config.setting_conditions import (auto_cruise_capable, car_facts, condition_states,
                                                           openpilot_auto_engage_capable)
from openpilot.kovapilot.tests import test_always_lateral_runtime as tal  # module imports: their tests are not collected again
from openpilot.kovapilot.tests import test_auto_engage as tae
from openpilot.kovapilot.tests import test_can_main_steer_1209 as tcm
from openpilot.kovapilot.vehicle import can_main_steer as cms
from openpilot.kovapilot.vehicle.always_lateral import apply_always_on_lateral
from openpilot.kovapilot.vehicle.pedal_resume import apply_pedal_resume, pedal_resume_supported
from openpilot.kovapilot.vehicle.stock_auto_cruise import apply_stock_auto_cruise, stock_auto_cruise_available
from openpilot.selfdrive.car.car_events import CarEvents
from openpilot.selfdrive.selfdrived.events import ET

EventName = log.OnroadEvent.EventName
GearShifter = car.CarState.GearShifter
ButtonType = car.CarState.ButtonEvent.Type
ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))
WAIT_STEPS = tcm.WAIT_STEPS
Drive = tcm.Drive


def oplong_cp(*, always_on=False, auto_cruise=False, lda=False, model="hyundai", param=1):
  """card: a CAN car with openpilot longitudinal and the flags of the saved settings, in card's order."""
  flags = int(HyundaiFlags.HAS_LDA_BUTTON) if lda else 0
  cp = car.CarParams.new_message(brand="hyundai", flags=flags, steerControlType="torque", carFingerprint="HYUNDAI_SONATA_LF",
                                 safetyConfigs=[{"safetyModel": model, "safetyParam": param}], pcmCruise=False,
                                 openpilotLongitudinalControl=True)
  apply_always_on_lateral(cp, always_on)
  cms.apply_can_main_steer(cp)
  apply_pedal_resume(cp, auto_cruise)
  apply_stock_auto_cruise(cp, auto_cruise)
  return cp


# *** card: the flags ***

def test_card_flags_on_openpilot_longitudinal_can():
  for always_on in (False, True):
    for auto_cruise in (False, True):
      cp = oplong_cp(always_on=always_on, auto_cruise=auto_cruise)
      alt = cp.alternativeExperience
      assert alt & AE.HYUNDAI_CAN_MAIN_STEER and cms.can_main_steer_enabled(cp) and cms.can_oplong_main_enabled(cp)
      assert bool(alt & AE.ALWAYS_ON_LATERAL) is always_on
      assert bool(alt & AE.PEDAL_RESUME) is auto_cruise  # the openpilot automatic cruise, the CAN FD flag
      assert not alt & AE.STOCK_AUTO_CRUISE  # the stock longitudinal CLU11 copies stay with stock longitudinal
      assert not stock_auto_cruise_available(cp) and not cms.can_stock_main_steer_available(cp)
  # the pedal flag needs the MAIN flag first (card order); a car without it is as before
  bare = car.CarParams.new_message(brand="hyundai", steerControlType="torque", safetyConfigs=[{"safetyModel": "hyundai"}],
                                   pcmCruise=False, openpilotLongitudinalControl=True)
  assert not pedal_resume_supported(bare) and not apply_pedal_resume(bare, True)
  for field in ("passive", "dashcamOnly", "notCar"):
    cp = oplong_cp()
    setattr(cp, field, True)
    assert not pedal_resume_supported(cp), field
  # stock longitudinal CAN: as kova_canmain_1209 (STOCK_AUTO_CRUISE, no PEDAL_RESUME)
  stock = tcm.can_cp(always_on=True, auto_cruise=True)
  assert apply_pedal_resume(stock, True) is False and stock.alternativeExperience & AE.STOCK_AUTO_CRUISE
  assert cms.can_stock_main_steer_available(stock) and not cms.can_oplong_main_enabled(stock)


def test_card_sets_the_main_flag_before_the_pedal_flag():
  with open(os.path.join(ROOT, "openpilot/kovapilot/addon/card.py"), encoding="utf-8") as f:
    src = f.read()
  a = src.index("apply_always_on_lateral(self.CP, read_always_on_steering(")
  b = src.index("apply_can_main_steer(self.CP)")
  c = src.index("apply_pedal_resume(self.CP, auto_cruise)")
  assert a < b < c


def test_no_lfa_button_on_openpilot_longitudinal_can():
  cp = oplong_cp(lda=True)
  assert not cms.can_lfa_button_engages(cp)
  d = Drive(cp)
  assert d.step(lfa=True) == [] and not d.rt.engaged


# *** both settings off: the MAIN starts off, the driver MAIN steers at once ***

def test_both_settings_off_driver_main_steers_at_once():
  d = Drive(oplong_cp(), main_on=False)  # carstate: the MAIN starts off
  d.step(n=200)
  assert not d.rt.engaged
  assert d.main(True) == [EventName.alwaysLateralEngaged]
  assert d.rt.engaged and d.rt.active
  assert d.main(False) == [EventName.alwaysLateralDisengaged] and not d.rt.engaged


# *** a setting on: our MAIN from the start (1 B) ***

def _started_on(cp):
  d = Drive(cp, gear="park", v_ego=0.0, main_on=True)  # carstate: the MAIN starts on
  d.step()
  d.cs.gearShifter = GearShifter.drive
  d.cs.vEgo = 10.0
  return d


def test_our_main_from_the_start_steers_from_the_first_accelerator_press_20_s_into_drive():
  for always_on, auto_cruise in ((True, False), (False, True), (True, True)):
    d = _started_on(oplong_cp(always_on=always_on, auto_cruise=auto_cruise))
    d.step(n=WAIT_STEPS - 10)
    d.cs.gasPressed = True  # inside the 20 s: nothing
    d.step()
    d.cs.gasPressed = False
    d.step()
    assert not d.rt.engaged
    d.step(n=20)  # the end of the wait is no start moment
    assert not d.rt.engaged
    d.cs.gasPressed = True
    assert d.step() == [EventName.alwaysLateralEngaged]
    assert d.rt.engaged and d.rt.active


def test_our_main_from_the_start_steers_at_the_release_after_the_wait():
  d = _started_on(oplong_cp(always_on=True))
  d.cs.gasPressed = True  # held over the end of the wait
  d.step(n=WAIT_STEPS + 20)
  assert not d.rt.engaged
  d.cs.gasPressed = False
  d.step()
  assert d.rt.engaged


def test_our_main_then_set_or_main_again_steers_at_once():
  d = _started_on(oplong_cp(always_on=True))
  d.step(n=50)
  d.enabled = True  # the driver SET
  d.step()
  assert d.rt.engaged
  d = _started_on(oplong_cp(always_on=True))
  d.step(n=50)
  assert d.main(False) == []  # nothing was steering
  assert d.main(True) == [EventName.alwaysLateralEngaged]
  assert d.rt.engaged and d.rt.active


def test_our_main_on_again_in_park_waits_like_ours():
  d = Drive(oplong_cp(always_on=True), main_on=True)  # the MAIN started on by the setting
  d.step()
  assert d.main(False) == []  # the driver turns it off in Drive (nothing steering yet)
  d.cs.gearShifter, d.cs.vEgo = GearShifter.park, 0.0
  d.step(n=MAIN_REON_HOLDOFF_FRAMES)  # carstate turns it on again in Park after the hold-off: no driver press then
  d.cs.cruiseState.available = True
  d.step()
  d.cs.gearShifter, d.cs.vEgo = GearShifter.drive, 10.0
  d.cs.gasPressed = True
  d.step()
  assert not d.rt.engaged  # ours: the 20 s in Drive first
  d.cs.gasPressed = False
  d.step(n=WAIT_STEPS)
  d.cs.gasPressed = True
  d.step()
  assert d.rt.engaged


def test_the_park_hold_off_is_longer_than_the_driver_window():
  assert MAIN_REON_HOLDOFF_FRAMES * alr.STEP_NS > alr.MAIN_PRESS_WINDOW_NS


def test_main_off_ends_steering_and_cruise_with_the_small_alert():
  d = _started_on(oplong_cp(always_on=True))
  d.step(n=10)
  d.enabled = True  # SET: cruise steers
  d.step(n=10)
  d.enabled = False  # selfdrived: wrongCarMode (USER_DISABLE) at the MAIN off
  d.cs.cruiseState.available = False
  assert d.step(EventName.wrongCarMode) == [EventName.alwaysLateralDisengaged]
  assert not d.rt.engaged


def test_cruise_off_by_brake_or_cancel_keeps_steering():
  for event in (EventName.pedalPressed, EventName.buttonCancel):
    d = Drive(oplong_cp())
    d.main(True)
    d.enabled = True
    d.step(n=10)
    d.enabled = False
    assert d.step(event) == [EventName.alwaysLateralEngaged] and d.rt.engaged and d.rt.active
    assert d.step(n=50) == [] and d.rt.active


def test_gear_pause_and_drive_resume_without_wait():
  d = Drive(oplong_cp())
  d.main(True)
  for gear in ("park", "reverse", "neutral"):
    d.cs.gearShifter = gear
    assert d.step(n=5) == []
    assert d.rt.engaged and not d.rt.active, gear
    d.cs.gearShifter = GearShifter.drive
    assert d.step() == [] and d.rt.engaged and d.rt.active and not d.rt.paused, gear


def test_belt_and_door_while_stopped_pause_as_before():
  d = Drive(oplong_cp())
  d.main(True)
  d.cs.vEgo, d.cs.standstill = 0.0, True
  assert d.step(EventName.seatbeltNotLatched, n=5) == []
  assert d.rt.engaged and d.rt.paused
  d.cs.vEgo, d.cs.standstill = 5.0, False
  assert d.step() == [] and d.rt.active


# *** 1 A: SET with the MAIN off does nothing ***

def test_set_with_the_main_off_is_no_entry():
  cp = oplong_cp()
  events = CarEvents(cp)
  cs = car.CarState.new_message(gearShifter="drive", vEgo=15.0, canValid=True)
  cs.cruiseState.available = False
  cs.buttonEvents = [car.CarState.ButtonEvent(type=ButtonType.decelCruise, pressed=False)]
  cs.buttonEnable = True
  out = events.update(cs, cs, car.CarControl.new_message())
  assert EventName.wrongCarMode in out.names and out.contains(ET.NO_ENTRY)
  cs.cruiseState.available = True
  out = events.update(cs, cs, car.CarControl.new_message())
  assert EventName.wrongCarMode not in out.names
  d = Drive(cp, main_on=False)
  d.step(n=100)  # selfdrived never engages: the runtime asks nothing
  assert not d.rt.engaged


# *** 2 A: the automatic cruise by the CAN FD openpilot longitudinal rules ***

def _auto_runtime(monkeypatch, tmp_path, *, auto_cruise=True, always_on=False):
  monkeypatch.setattr(auto_engage_settings, "status_path", lambda: tmp_path / "auto-engage.json")
  cp = oplong_cp(always_on=always_on, auto_cruise=auto_cruise)
  params = SimpleNamespace(get=lambda key, **kwargs: 40 if key == "InitialCruiseSpeedKph" else {
    "schemaVersion": 1, "revision": 0, "values": {AUTO_CRUISE_KEY: int(auto_cruise)},
  })
  sm = tae.Inputs(
    deviceState=log.DeviceState.new_message(started=True, startedMonoTime=1_000_000_000),
    pandaStates=[log.PandaState.new_message(safetyModel="hyundai", safetyParam=1, controlsAllowed=True,
                                            alternativeExperience=cp.alternativeExperience)],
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
  return tae.SelfdriveStep(monkeypatch, cp, params, sm)


def test_automatic_cruise_supported_with_pedal_resume(monkeypatch, tmp_path):
  runtime = _auto_runtime(monkeypatch, tmp_path)
  ae = runtime.sd.auto_engage
  assert ae.supported and ae.pedal is not None and ae.main is None and not ae.stock


def test_automatic_cruise_starts_20_s_into_drive_at_the_accelerator(monkeypatch, tmp_path):
  runtime = _auto_runtime(monkeypatch, tmp_path)
  runtime.depart()
  assert runtime.step()


def test_automatic_cruise_not_in_the_first_20_s(monkeypatch, tmp_path):
  runtime = _auto_runtime(monkeypatch, tmp_path)
  assert not runtime.step()
  runtime.cs.gearShifter = "drive"
  runtime.cs.standstill = False
  runtime.cs.vEgo = 15.0
  for _ in range(20):
    assert not runtime.step()
  runtime.cs.gasPressed = True
  assert not runtime.step()
  runtime.cs.gasPressed = False
  assert not runtime.step()


def test_automatic_cruise_only_with_the_main_on(monkeypatch, tmp_path):
  runtime = _auto_runtime(monkeypatch, tmp_path)
  runtime.cs.cruiseState.available = False  # the MAIN off
  runtime.depart()
  assert not runtime.step()


def test_automatic_cruise_wheel_limit(monkeypatch, tmp_path):
  runtime = _auto_runtime(monkeypatch, tmp_path)
  runtime.cs.steeringAngleDeg = 75.0
  runtime.depart()
  assert not runtime.step()


def test_automatic_cruise_cancel_locks_it(monkeypatch, tmp_path):
  runtime = _auto_runtime(monkeypatch, tmp_path)
  runtime.depart(press=False)
  assert not runtime.step()
  runtime.cs.buttonEvents = [car.CarState.ButtonEvent(type=ButtonType.cancel, pressed=True)]
  assert not runtime.step(EventName.buttonCancel)
  runtime.cs.buttonEvents = []
  for gas in (True, False, True):
    runtime.cs.gasPressed = gas
    assert not runtime.step()  # the driver turned cruise off: not again by itself


def test_automatic_cruise_after_the_driver_main_off_and_on(monkeypatch, tmp_path):
  runtime = _auto_runtime(monkeypatch, tmp_path)
  runtime.depart(press=False)
  assert not runtime.step()
  # the driver MAIN off (carstate: cruise unavailable): nothing at the accelerator
  runtime.cs.buttonEvents = [car.CarState.ButtonEvent(type=ButtonType.mainCruise, pressed=True)]
  runtime.cs.cruiseState.available = False
  assert not runtime.step()
  runtime.cs.buttonEvents = []
  for gas in (True, False):
    runtime.cs.gasPressed = gas
    assert not runtime.step()
  # the driver MAIN on again: the next accelerator moment starts (pedal resume; vault CRUISE-STATE-MODEL 5)
  runtime.cs.buttonEvents = [car.CarState.ButtonEvent(type=ButtonType.mainCruise, pressed=True)]
  runtime.cs.cruiseState.available = True
  assert not runtime.step()
  runtime.cs.buttonEvents = []
  assert not runtime.step()
  runtime.cs.gasPressed = True
  assert runtime.step()


def test_automatic_cruise_off_requests_nothing(monkeypatch, tmp_path):
  runtime = _auto_runtime(monkeypatch, tmp_path, auto_cruise=False, always_on=True)
  ae = runtime.sd.auto_engage
  assert ae.supported and ae.pedal is None  # no panda flag without the setting
  runtime.depart()
  assert not runtime.step()


# *** the link ***

def test_link_automatic_cruise_supported():
  cp = oplong_cp()
  assert openpilot_auto_engage_capable(cp) and auto_cruise_capable(cp)
  states = condition_states(car_facts(cp), release_branch=False, longitudinal_saved=True, disengage_on_accelerator=False)
  assert states["autoCruiseCapable"] == "met"


def test_setting_texts():
  with open(os.path.join(ROOT, "openpilot/kovapilot/config/kova_params.json"), encoding="utf-8") as f:
    data = json.load(f)
  settings = {s["key"]: s for s in data["settings"]}
  always_on, auto_cruise = settings["steering.always_on"], settings["engagement.auto_cruise"]
  assert "openpilot 종방향 CAN 차량도 같고, 두 설정을 모두 끄면 MAIN이 꺼진 채 시동되며" in always_on["description"]["ko"]
  assert "with both settings off MAIN starts off at ignition" in always_on["description"]["en"]
  assert "현대·기아 CAN 차량(openpilot 종방향)은 openpilot이 같은 규칙으로 켭니다" in auto_cruise["description"]["ko"]
  assert "Hyundai/Kia CAN vehicles with openpilot longitudinal openpilot engages" in auto_cruise["description"]["en"]
  assert always_on["description"]["ko"].endswith("다음 시동부터 적용됩니다.")
  text = json.dumps(data, ensure_ascii=False)
  assert "CAN 차는 openpilot 종방향 자동 켜기를 아직 지원 안 함" not in text


# *** unchanged: stock longitudinal CAN, CAN FD ***

def test_stock_longitudinal_can_and_canfd_unchanged():
  stock = tcm.can_cp(always_on=True)
  assert not AlwaysLateralRuntime(stock).can_main_oplong
  d = Drive(stock, main_on=True)
  d.step(n=WAIT_STEPS + 50)
  d.cs.gasPressed = True
  d.step()
  assert not d.rt.engaged  # a MAIN on at the start asks nothing there (kova_canmain_1209)
  for cp in (tal._cp(), tal._cp(always_on=False)):
    flagged = tal._cp() if cp.alternativeExperience & AE.ALWAYS_ON_LATERAL else tal._cp(always_on=False)
    flagged.alternativeExperience |= AE.HYUNDAI_CAN_MAIN_STEER
    assert not cms.can_main_steer_enabled(flagged) and not cms.can_oplong_main_enabled(flagged)
    assert not AlwaysLateralRuntime(flagged).can_main_oplong
