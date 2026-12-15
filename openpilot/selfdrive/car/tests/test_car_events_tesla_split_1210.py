"""KOVA kova_teslasplit_1210 (janpoo 12/10 07:48 '오토스티어 켜면 콤마는 즉시 중단·순정대로', 09:50 진행, 10:10 A): TESLA_MODEL_Y_HW45 Gen2 and
the car's Autosteer setting through the car events, the state machine and the controlsd cancel formula as they are (no change here).
KOVA kova_teslawait_1210 (janpoo 12/10 11:00·11:22 B '메뉴 켰던 TACC 동안 콤마 기다림'): opendbc carstate reads the stock cruise as not
engaged once the setting is on in that cruise, until it ends. So: engaged openpilot -> setting on = pcmDisable (USER_DISABLE, one
disengage chime) and no cancel after; setting on + TACC = no engagement and no cancel (the stock TACC and Autosteer go on); setting off
again with TACC on = still no engagement, no cancel, no alert or chime (the driver steers); TACC off and on again = pcmEnable. TACC with
the setting off engages as before. A setting change while TACC is off does not wait.
KOVA kova_teslawait_1210: 테슬라 HW4.5 Gen2 차 메뉴 오토스티어(B) — 켜져 있던 콤마는 pcmDisable(띵 한 번)로 놓고 그 뒤 취소 0 · 메뉴 켬 + TACC = 안 켜짐·
취소 0 · 메뉴를 다시 꺼도(TACC 켜진 채) 안 켜짐·취소 0·알림·띵 0 · TACC 끄고 다시 켜면 pcmEnable · 메뉴 끔 TACC = 지금처럼 켜짐.
car_events·state·controlsd 식은 고침 0."""
from pathlib import Path

from openpilot.cereal import log
from opendbc.car.structs import car
from opendbc.car.tesla.tests.test_gen2_layout import CLOSED_DOORS, merge
from opendbc.car.tesla.tests.test_tesla_hw45_lateral_1210 import Gen2Harness, gen2_CP
from openpilot.selfdrive.car.car_events import CarEvents
from openpilot.selfdrive.selfdrived.events import EVENTS, ET
from openpilot.selfdrive.selfdrived.state import StateMachine

EN = log.OnroadEvent.EventName
State = log.SelfdriveState.OpenpilotState
AudibleAlert = log.SelfdriveState.AudibleAlert
CANCEL_LINE = "CC.cruiseControl.cancel = CS.cruiseState.enabled and (not CC.enabled or not self.CP.pcmCruise)"
STANDBY, ENABLED = 1, 2  # DI_cruiseState


def car_values(cruise_state: int, autosteer: int) -> dict:
  return merge(CLOSED_DOORS, {"DI_state": {"DI_cruiseState": cruise_state, "DI_speedUnits": 1, "DI_digitalSpeed": 60.0},
                              "DAS_settings": {"DAS_autosteerEnabled": autosteer},
                              "DI_systemStatus": {"DI_gear": 4},
                              "DI_speed": {"DI_vehicleSpeed": 50.0},
                              "ESP_status": {"ESP_driverBrakeApply": 1},
                              "EPAS3S_sysStatus": {"EPAS3S_eacStatus": 1, "EPAS3S_torsionBarTorque": 0.0}})


class Drive:
  """carState from the opendbc Gen2 harness (belt latched, doors closed, Drive, 50 km/h) -> CarEvents -> StateMachine -> cancel."""

  def __init__(self):
    self.CP = gen2_CP()
    self.h = Gen2Harness(self.CP)
    self.events = CarEvents(self.CP)
    self.sm = StateMachine()
    self.cs_prev = self.h.belt(1, 60, car_values(1, 0))
    self.cc = car.CarControl.new_message()  # not read by the Tesla car events
    self.enabled = False

  def step(self, cruise_state: int, autosteer: int):
    cs = self.h.belt(1, 1, car_values(cruise_state, autosteer))
    assert cs.canValid
    events = self.events.update(cs, self.cs_prev, self.cc, self.enabled, self.enabled)
    self.enabled, _ = self.sm.update(events)
    cancel = cs.cruiseState.enabled and (not self.enabled or not self.CP.pcmCruise)  # controlsd.py, CANCEL_LINE
    self.cs_prev = cs
    return cs, events, cancel


def quiet(d: Drive, events) -> bool:
  """KOVA kova_teslawait_1210: openpilot stays off with nothing to show or play — the events of plain driving with TACC off (pcmDisable
  only, USER_DISABLE has no effect while disabled), no alert type but PERMANENT and no PERMANENT alert."""
  return (d.sm.state == State.disabled and d.sm.current_alert_types == [ET.PERMANENT] and set(events.names) == {EN.pcmDisable}
          and not any(ET.PERMANENT in EVENTS[name] for name in events.names))


def test_cancel_formula_is_controlsd():
  src = (Path(__file__).resolve().parents[2] / "controls" / "controlsd.py").read_text()
  assert CANCEL_LINE in src


def test_tacc_with_setting_off_engages_as_before():
  d = Drive()
  cs, events, cancel = d.step(2, 0)
  assert cs.cruiseState.enabled and events.contains(ET.ENABLE) and not events.contains(ET.NO_ENTRY)
  assert d.sm.state == State.enabled and not cancel


def test_setting_on_while_engaged_lets_go_once():
  d = Drive()
  d.step(2, 0)
  assert d.sm.state == State.enabled
  cs, events, cancel = d.step(2, 1)
  assert not cs.cruiseState.enabled and cs.invalidLkasSetting
  assert EN.pcmDisable in events.names
  assert d.sm.state == State.disabled and ET.USER_DISABLE in d.sm.current_alert_types
  assert EVENTS[EN.pcmDisable][ET.USER_DISABLE].audible_alert == AudibleAlert.disengage
  assert not cancel
  # TACC goes on with the setting on: no second disengage, never a cancel
  for _ in range(100):
    cs, events, cancel = d.step(2, 1)
    assert d.sm.state == State.disabled and ET.USER_DISABLE not in d.sm.current_alert_types
    assert not cancel
  # KOVA kova_teslawait_1210 (janpoo 12/10 11:22 B): the setting off again in that TACC: openpilot stays off, quiet, no cancel (200 steps)
  for _ in range(200):
    cs, events, cancel = d.step(ENABLED, 0)
    assert cs.cruiseState.available and not cs.cruiseState.enabled
    assert quiet(d, events) and not cancel


def test_setting_on_tacc_does_not_engage_or_cancel():
  d = Drive()
  for _ in range(5):
    d.step(1, 1)
  for _ in range(100):
    cs, events, cancel = d.step(2, 1)
    assert cs.cruiseState.available and not cs.cruiseState.enabled
    assert not events.contains(ET.ENABLE)
    assert EN.invalidLkasSetting in events.names
    assert d.sm.state == State.disabled
    assert not cancel


def test_setting_off_with_tacc_on_waits():
  # KOVA kova_teslawait_1210 (janpoo 12/10 11:22 B): kova_teslasplit_1210 A engaged here (pcmEnable); B waits until that TACC ends
  # KOVA kova_teslawait_1210: A 는 여기서 켜졌음(pcmEnable), B 는 그 TACC 가 끝날 때까지 기다림(안 켜짐·취소 0·알림·띵 0)
  d = Drive()
  for _ in range(10):
    d.step(2, 1)
  assert d.sm.state == State.disabled
  for _ in range(250):  # 5 s at 50 Hz
    cs, events, cancel = d.step(ENABLED, 0)
    assert cs.cruiseState.available and not cs.cruiseState.enabled and not cs.invalidLkasSetting
    assert EN.pcmEnable not in events.names and not events.contains(ET.ENABLE)
    assert quiet(d, events) and not cancel


def test_tacc_off_is_quiet():
  # KOVA kova_teslawait_1210: the baseline quiet() compares with — TACC off (standby), setting off
  d = Drive()
  for _ in range(10):
    cs, events, cancel = d.step(STANDBY, 0)
    assert quiet(d, events) and not cancel


def test_tacc_off_and_on_again_engages():
  # KOVA kova_teslawait_1210 (janpoo 12/10 11:22 B): after the wait, TACC off with the button and on again = openpilot engages
  d = Drive()
  for _ in range(10):
    d.step(ENABLED, 1)
  for _ in range(250):
    d.step(ENABLED, 0)
  assert d.sm.state == State.disabled
  for _ in range(50):  # TACC off: 1 s
    cs, events, cancel = d.step(STANDBY, 0)
    assert quiet(d, events) and not cancel
  cs, events, cancel = d.step(ENABLED, 0)  # on again
  assert cs.cruiseState.enabled and EN.pcmEnable in events.names and not events.contains(ET.NO_ENTRY)
  assert d.sm.state == State.enabled and ET.ENABLE in d.sm.current_alert_types and not cancel
  for _ in range(100):
    cs, events, cancel = d.step(ENABLED, 0)
    assert d.sm.state == State.enabled and not cancel


def test_setting_changed_while_tacc_off_does_not_wait():
  # KOVA kova_teslawait_1210 (janpoo 12/10 11:22 B): a setting change while TACC is off does not wait
  d = Drive()
  for _ in range(50):
    d.step(STANDBY, 1)
  for _ in range(50):
    d.step(STANDBY, 0)
  cs, events, cancel = d.step(ENABLED, 0)
  assert cs.cruiseState.enabled and EN.pcmEnable in events.names
  assert d.sm.state == State.enabled and not cancel
