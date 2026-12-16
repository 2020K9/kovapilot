"""KOVA kova_canmain_1209 (janpoo 12/09 20:20, 20:40 'can 은 main 을 켜는 것 자체가 조향', 21:01 '구현 진행하고 push해줘' ①B·②A,
21:06 '내 차랑 달라 내 기록을 보면 안되'): on a Hyundai/Kia CAN car with stock longitudinal the cruise MAIN is the steering switch.

card sets HYUNDAI_CAN_MAIN_STEER on the supported cars (no setting). A driver MAIN steers at once (also with both settings off), our
MAIN (always-on steering or the automatic cruise on) from the first accelerator press or release 20 s into Drive (1 B), earlier with
SET or the MAIN turned off and on; the MAIN off turns it off with the small alert (2 A); the cruise ended by the brake or CANCEL keeps
the steering; P, R and N pause and Drive resumes at once; the LFA (LDW) button where the car has it; the link shows the automatic
cruise supported on these cars. CAN FD cars and openpilot longitudinal CAN cars are unchanged. The 12/08 Sorento drive scenes
(00000015, sor_err_1208 tl2: the times only) give the expected new behavior.
KOVA kova_canmain_1209: CAN 차 MAIN 조향 스위치 새 시험(card 비트·운전자/콤마 MAIN·MAIN 끔 알림·크루즈 꺼짐 이어 감·기어 쉼·LFA·링크·
CAN FD·openpilot 종방향 CAN 그대로·12/08 쏘렌토 장면 시각).
"""
import json
import os
import random

from opendbc.car.hyundai.can_main_steer import can_auto_main_enabled
from opendbc.car.hyundai.values import HyundaiFlags
from opendbc.car.structs import car
from opendbc.safety import ALTERNATIVE_EXPERIENCE as AE
from openpilot.cereal import log
from openpilot.kovapilot.bridges import always_lateral_runtime as alr
from openpilot.kovapilot.bridges.always_lateral_runtime import AlwaysLateralRuntime
from openpilot.kovapilot.config.setting_conditions import auto_cruise_capable, car_facts, condition_states
from openpilot.kovapilot.engagement.pedal_resume import DRIVE_AUTO_START_WAIT_NS
from openpilot.kovapilot.tests import test_always_lateral_runtime as tal  # module import: its tests are not collected again
from openpilot.kovapilot.vehicle import can_main_steer as cms
from openpilot.kovapilot.vehicle.always_lateral import apply_always_on_lateral
from openpilot.kovapilot.vehicle.stock_auto_cruise import apply_stock_auto_cruise, stock_auto_cruise_flag
from openpilot.selfdrive.selfdrived.events import Events

EventName = log.OnroadEvent.EventName
GearShifter = car.CarState.GearShifter
ALERTS = tal.ALERTS
ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__)))))
STEP = 0.01  # selfdrived steps the runtime at 100 Hz
WAIT_STEPS = DRIVE_AUTO_START_WAIT_NS // alr.STEP_NS


def can_cp(*, always_on=False, auto_cruise=False, lda=False, fingerprint="KIA_SORENTO", long=False, model="hyundai"):
  """card: a CAN car with stock longitudinal (the default) and the flags of the saved settings."""
  flags = int(HyundaiFlags.HAS_LDA_BUTTON) if lda else 0
  cp = car.CarParams.new_message(brand="hyundai", flags=flags, steerControlType="torque", safetyConfigs=[{"safetyModel": model}],
                                 carFingerprint=fingerprint, pcmCruise=not long, openpilotLongitudinalControl=long)
  apply_always_on_lateral(cp, always_on)
  cms.apply_can_main_steer(cp)
  apply_stock_auto_cruise(cp, auto_cruise)
  return cp


class Drive:
  def __init__(self, cp, gear="drive", v_ego=15.0, main_on=False):
    self.rt = AlwaysLateralRuntime(cp)
    self.sm = tal.SM()
    self.cs = car.CarState.new_message(gearShifter=gear, vEgo=v_ego)
    self.cs.cruiseState.available = main_on
    self.enabled = False

  def step(self, *event_names, main_press=False, lfa=False, n=1):
    added = []
    for _ in range(n):
      buttons = []
      if main_press:
        buttons.append({"type": "mainCruise", "pressed": True})
      if lfa:
        buttons.append({"type": "lkas", "pressed": True})
      self.cs.buttonEvents = buttons
      events = Events()
      for name in event_names:
        events.add(name)
      self.rt.update(self.cs, self.sm, events, self.enabled)
      added += [name for name in events.names if name in ALERTS]
    return added

  def main(self, on, driver=True):
    """The MAIN turns on or off 0.05 s after a driver MAIN press (12/08 Sorento: 0.03 to 0.06 s), or by itself (our press)."""
    added = []
    if driver:
      added += self.step(main_press=True)
      added += self.step(n=4)
    self.cs.cruiseState.available = on
    added += self.step()
    return added

  def state(self):
    return (self.rt.engaged, self.rt.active, self.rt.paused, self.rt.driver_off)


# *** card: the flag ***

def test_card_flag_on_supported_cars_whatever_the_settings():
  for always_on in (False, True):
    for auto_cruise in (False, True):
      cp = can_cp(always_on=always_on, auto_cruise=auto_cruise)
      alt = cp.alternativeExperience
      assert alt & AE.HYUNDAI_CAN_MAIN_STEER and cms.can_main_steer_enabled(cp)
      assert bool(alt & AE.ALWAYS_ON_LATERAL) is always_on  # the always-on flag keeps its meaning (setting on)
      assert bool(alt & AE.STOCK_AUTO_CRUISE) is auto_cruise  # the automatic cruise flag now also on CAN
      assert can_auto_main_enabled(cp) is (always_on or auto_cruise)
      assert stock_auto_cruise_flag(cp) is auto_cruise
  # KOVA kova_canmain2_1210 (janpoo 12/10 09:29, 09:42 승인): openpilot longitudinal CAN takes the flag too (before: not)
  assert cms.apply_can_main_steer(can_cp(long=True))
  for cp in (tal._cp(always_on=False), can_cp(model="hyundaiCanfd")):
    assert not cms.apply_can_main_steer(cp) and not cp.alternativeExperience & AE.HYUNDAI_CAN_MAIN_STEER
  cp = can_cp()
  cp.passive = True
  assert not cms.apply_can_main_steer(cp)
  # the other flags are kept
  cp = can_cp(always_on=True)
  before = cp.alternativeExperience
  assert cms.apply_can_main_steer(cp) and cp.alternativeExperience == before


def test_card_sets_it_once_per_session_after_always_on():
  with open(os.path.join(ROOT, "openpilot/kovapilot/addon/card.py"), encoding="utf-8") as f:
    src = f.read()
  a = src.index("apply_always_on_lateral(self.CP, read_always_on_steering(")
  b = src.index("apply_can_main_steer(self.CP)")
  c = src.index("apply_stock_auto_cruise(self.CP, auto_cruise)")
  assert a < b < c


def test_flag_bit_is_free_and_fits_int16():
  used = [v for k, v in vars(AE).items() if k.isupper() and k not in ("HYUNDAI_CAN_MAIN_STEER", "DEFAULT")]
  assert AE.HYUNDAI_CAN_MAIN_STEER == 32 and all(not (32 & v) for v in used)
  assert sum(used) + 32 < 2 ** 15
  header = os.path.join(ROOT, "opendbc_repo/opendbc/safety/declarations.h")
  if os.path.exists(header) and "ALT_EXP" in open(header, encoding="utf-8").read():
    assert "#define ALT_EXP_HYUNDAI_CAN_MAIN_STEER 32U" in open(header, encoding="utf-8").read()


# *** the driver MAIN ***

def test_driver_main_steers_at_once_with_both_settings_off():
  for always_on, auto_cruise in ((False, False), (True, False), (False, True), (True, True)):
    d = Drive(can_cp(always_on=always_on, auto_cruise=auto_cruise))
    d.step(n=5)
    assert not d.rt.engaged
    assert d.main(True) == [EventName.alwaysLateralEngaged]
    assert d.rt.engaged and d.rt.active


def test_main_off_turns_steering_off_with_the_small_alert():
  d = Drive(can_cp())
  d.main(True)
  assert d.main(False) == [EventName.alwaysLateralDisengaged]
  assert d.state() == (False, False, False, False)
  # at 80 km/h the same, at once
  d = Drive(can_cp(always_on=True), v_ego=80 / 3.6)
  d.main(True)
  d.step(n=100)
  assert d.main(False) == [EventName.alwaysLateralDisengaged] and not d.rt.engaged


def test_cruise_off_by_brake_or_cancel_keeps_steering():
  for event in (EventName.pedalPressed, EventName.buttonCancel):
    d = Drive(can_cp())
    d.main(True)
    d.enabled = True
    d.step(n=10)  # SET: cruise steers
    d.enabled = False
    # always-on lateral takes over from the cruise with its alert, as on every always-on car (not a disengagement)
    assert d.step(event) == [EventName.alwaysLateralEngaged] and d.rt.engaged and d.rt.active
    assert d.step(n=50) == [] and d.rt.active
    assert d.main(False) == [EventName.alwaysLateralDisengaged]


def test_a_main_already_on_at_the_start_asks_nothing():
  d = Drive(can_cp(), main_on=True)
  d.step(n=200)
  assert not d.rt.engaged
  d.enabled = True  # SET
  d.step()
  assert d.rt.engaged
  d.enabled = False
  d.step(n=10)
  assert d.rt.engaged  # continues after the cruise


def test_driver_main_in_park_steers_in_drive_at_once():
  d = Drive(can_cp(), gear="park", v_ego=0.0)
  d.main(True)
  d.step(n=50)
  assert not d.rt.engaged
  d.cs.gearShifter = GearShifter.drive
  d.step()
  assert d.rt.engaged and d.rt.active


def test_entry_block_waits():
  d = Drive(can_cp())
  d.step(main_press=True)
  d.cs.cruiseState.available = True
  for _ in range(20):
    d.step(EventName.calibrationIncomplete)
  assert not d.rt.engaged
  d.step()
  assert d.rt.engaged


def test_gear_pause_and_drive_resume_without_wait():
  d = Drive(can_cp())
  d.main(True)
  for gear in ("park", "reverse", "neutral"):
    d.cs.gearShifter = gear
    assert d.step(n=5) == []
    assert d.rt.engaged and not d.rt.active, gear
    d.cs.gearShifter = GearShifter.drive
    assert d.step() == [] and d.rt.engaged and d.rt.active and not d.rt.paused, gear
  # the MAIN off while paused turns it off
  d.cs.gearShifter = GearShifter.neutral
  d.step()
  assert d.rt.paused
  assert d.main(False) == [EventName.alwaysLateralDisengaged] and not d.rt.engaged


def test_belt_and_door_while_stopped_pause_as_before():
  d = Drive(can_cp())
  d.main(True)
  d.cs.vEgo, d.cs.standstill = 0.0, True
  assert d.step(EventName.seatbeltNotLatched, n=5) == []
  assert d.rt.engaged and d.rt.paused
  d.cs.vEgo, d.cs.standstill = 5.0, False
  assert d.step() == [] and d.rt.active


# *** our MAIN (1 B) ***

def _comma_main(cp, gear="drive"):
  d = Drive(cp, gear=gear)
  d.step()
  d.main(True, driver=False)
  return d


def test_comma_main_steers_from_the_first_accelerator_press_20_s_into_drive():
  d = _comma_main(can_cp(always_on=True))  # 2 steps in Drive
  d.step(n=WAIT_STEPS - 10)
  d.cs.gasPressed = True  # a press and a release inside the 20 s: nothing
  d.step()
  d.cs.gasPressed = False
  d.step()
  assert not d.rt.engaged
  d.step(n=20)  # the end of the wait is no start moment
  assert not d.rt.engaged
  d.cs.gasPressed = True
  d.step()
  assert d.rt.engaged and d.rt.active


def test_comma_main_steers_at_the_release_after_the_wait():
  d = _comma_main(can_cp(auto_cruise=True))
  d.cs.gasPressed = True  # held over the end of the wait
  d.step(n=WAIT_STEPS + 20)
  assert not d.rt.engaged
  d.cs.gasPressed = False
  d.step()
  assert d.rt.engaged


def test_comma_main_wait_restarts_out_of_drive():
  d = _comma_main(can_cp(auto_cruise=True))
  d.step(n=WAIT_STEPS + 10)
  d.cs.gearShifter = GearShifter.neutral
  d.step(EventName.wrongGear, n=10)
  d.cs.gearShifter = GearShifter.drive
  d.step(n=10)
  d.cs.gasPressed = True
  d.step()
  assert not d.rt.engaged  # 20 s again after N
  d.cs.gasPressed = False
  d.step(n=WAIT_STEPS)
  d.cs.gasPressed = True
  d.step()
  assert d.rt.engaged


def test_comma_main_then_driver_set_or_main_again_steers_at_once():
  d = _comma_main(can_cp(always_on=True))
  d.step(n=50)
  d.enabled = True  # the driver SET
  d.step()
  assert d.rt.engaged
  d = _comma_main(can_cp(always_on=True))
  d.step(n=50)
  d.main(False)
  d.main(True)
  assert d.rt.engaged and d.rt.active


def test_driver_main_too_long_before_counts_as_ours():
  d = Drive(can_cp(always_on=True))
  d.step(main_press=True)
  d.step(n=int(alr.MAIN_PRESS_WINDOW_NS // alr.STEP_NS) + 1)
  d.cs.cruiseState.available = True
  d.step(n=10)
  assert not d.rt.engaged


# *** the LFA (LDW) button ***

def test_lfa_button_on_can_cars_that_have_it():
  d = Drive(can_cp(lda=True, fingerprint="HYUNDAI_SONATA_LF"))
  assert d.step(lfa=True) == [EventName.alwaysLateralEngaged] and d.rt.engaged
  assert d.step(lfa=True) == [EventName.alwaysLateralDisengaged] and not d.rt.engaged
  # with cruise steering: the steering only, cruise on (driver_off), like CAN FD
  d.main(True)
  d.enabled = True
  d.step()
  assert d.step(lfa=True) == [EventName.alwaysLateralDisengaged] and d.rt.driver_off
  # the Sorento waits for its signal in a log; a car without the button ignores it
  for cp in (can_cp(lda=True), can_cp(lda=False, fingerprint="HYUNDAI_SONATA_LF")):
    d = Drive(cp)
    assert d.step(lfa=True) == [] and not d.rt.engaged
  assert cms.CAN_LFA_BUTTON_UNCONFIRMED == ("KIA_SORENTO",)


# *** the link: the automatic cruise of CAN cars with stock longitudinal ***

def test_link_automatic_cruise_supported_on_can_stock_longitudinal():
  cp = can_cp()
  assert auto_cruise_capable(cp)
  states = condition_states(car_facts(cp), release_branch=False, longitudinal_saved=False, disengage_on_accelerator=False)
  assert states["autoCruiseCapable"] == "met"
  # KOVA kova_canmain2_1210 (janpoo 12/10 09:29, 09:42 승인 ②A): openpilot longitudinal CAN supported too (before: not, 12/07)
  assert auto_cruise_capable(can_cp(long=True))
  assert apply_stock_auto_cruise(cp, True) and cp.alternativeExperience & AE.STOCK_AUTO_CRUISE
  assert not apply_stock_auto_cruise(cp, False) and not cp.alternativeExperience & AE.STOCK_AUTO_CRUISE


# *** unchanged: CAN FD and openpilot longitudinal CAN ***

def _random_drive(cp, seed, steps=3000):
  rng = random.Random(seed)
  d = Drive(cp)
  out = []
  for _ in range(steps):
    if rng.random() < 0.02:
      d.enabled = not d.enabled
    if rng.random() < 0.02:
      d.cs.cruiseState.available = not d.cs.cruiseState.available
    if rng.random() < 0.01:
      d.cs.gearShifter = rng.choice(("drive", "park", "neutral", "reverse"))
    d.cs.gasPressed = rng.random() < 0.3
    events = [rng.choice((EventName.wrongGear, EventName.pedalPressed, EventName.wrongCarMode))] if rng.random() < 0.05 else []
    added = d.step(*events, main_press=rng.random() < 0.02, lfa=rng.random() < 0.02)
    out.append((d.state(), tuple(added)))
  return out


def test_canfd_and_openpilot_longitudinal_can_unchanged():
  # KOVA kova_canmain2_1210 (janpoo 12/10 09:29, 09:42 승인): openpilot longitudinal CAN left this range - the flag turns its MAIN
  # switch on (tests/test_can_oplong_main_1210.py); CAN FD as before
  for make in (lambda: tal._cp(), lambda: tal._cp(always_on=False)):
    for seed in range(4):
      cp, flagged = make(), make()
      flagged.alternativeExperience |= AE.HYUNDAI_CAN_MAIN_STEER  # the flag alone does not turn it on there
      assert not cms.can_main_steer_enabled(flagged)
      assert _random_drive(cp, seed) == _random_drive(flagged, seed)


def test_can_car_without_the_flag_is_as_before():
  cp = can_cp(always_on=True)
  old = car.CarParams.new_message(brand="hyundai", steerControlType="torque", safetyConfigs=[{"safetyModel": "hyundai"}],
                                  alternativeExperience=AE.ALWAYS_ON_LATERAL)
  assert cp.alternativeExperience & AE.HYUNDAI_CAN_MAIN_STEER and not old.alternativeExperience & AE.HYUNDAI_CAN_MAIN_STEER
  d = Drive(old)
  d.main(True)
  assert not d.rt.engaged  # MAIN alone is no engagement without the flag
  d.enabled = True
  d.step()
  d.enabled = False
  d.main(False)
  assert d.rt.engaged  # and the MAIN off does not end it


# *** the 12/08 Sorento drive (00000015, rlog times of sor_err_1208 out/tl2.txt, KST) with the new rules ***

def test_sorento_1208_scenes():
  # 15:39:03.92 driver MAIN press while cruise steers, 03.95 MAIN off (wrongCarMode, openpilot disabled)
  # 15:39:05.08 press, 05.13 MAIN on, 05.28 release / 06.16 press, 06.19 MAIN off / 08.29 press, 08.35 MAIN on /
  # 09.04 SET (decelCruise), 09.07 pcmEnable (about 45 to 52 km/h, Drive)
  t0 = 3.0
  timeline = [(3.92, "press"), (3.95, "off"), (5.08, "press"), (5.13, "on"), (6.16, "press"), (6.19, "off"), (8.29, "press"),
              (8.35, "on"), (9.07, "enabled")]
  d = Drive(can_cp(), v_ego=50 / 3.6, main_on=True)
  d.enabled = True
  d.step()
  assert d.rt.engaged  # the cruise engagement before 15:39:03 armed it
  seen = {}
  t = t0
  while t < 10.0:
    names = [k for v, k in timeline if abs(v - t) < STEP / 2]
    press = "press" in names
    if "off" in names:
      d.cs.cruiseState.available = False
      d.enabled = False
    if "on" in names:
      d.cs.cruiseState.available = True
    if "enabled" in names:
      d.enabled = True
    added = d.step(main_press=press)
    for name in names:
      seen[name, round(t, 2)] = (d.rt.engaged, tuple(added))
    t = round(t + STEP, 2)
  # 03.95: MAIN off = steering off + the small alert / 05.13: on at once / 06.19: off + alert / 08.35: on at once / 09.07: on
  assert seen["off", 3.95] == (False, (EventName.alwaysLateralDisengaged,))
  assert seen["on", 5.13] == (True, (EventName.alwaysLateralEngaged,))
  assert seen["off", 6.19] == (False, (EventName.alwaysLateralDisengaged,))
  assert seen["on", 8.35] == (True, (EventName.alwaysLateralEngaged,))
  assert seen["enabled", 9.07][0] is True


# *** the app text ***

def test_setting_texts():
  with open(os.path.join(ROOT, "openpilot/kovapilot/config/kova_params.json"), encoding="utf-8") as f:
    settings = {s["key"]: s for s in json.load(f)["settings"]}
  always_on, auto_cruise = settings["steering.always_on"], settings["engagement.auto_cruise"]
  assert "현대·기아 CAN 차량(순정 크루즈)은 MAIN이 조향 스위치입니다" in always_on["description"]["ko"]
  assert "MAIN is the steering switch" in always_on["description"]["en"]
  assert "현대·기아 CAN 차량(순정 크루즈)도" in auto_cruise["description"]["ko"]
  assert "Hyundai/Kia CAN vehicles with stock cruise too" in auto_cruise["description"]["en"]
  assert always_on["description"]["ko"].endswith("다음 시동부터 적용됩니다.")
  assert always_on["description"]["en"].endswith("Applies from the next start.")
