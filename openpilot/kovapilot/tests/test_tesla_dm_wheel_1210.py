"""KOVA kova_tesladm_1210 (janpoo 12/10 20:04 '이 테슬라 차량에는 캔슬 버튼이 없는데 dm을 어떻게 꺼야할까?', 20:25 'A로 해줘'): driver
monitoring off and on with the right scroll wheel on the Tesla Model Y HW4.5 (Gen2 layout with vehicle CAN). The opendbc carstate
reports the wheel press as cancel press and release events only in Park at standstill; the existing parked three-cancel gesture
(engagement/dm_session_disable.py, as dmonitoringd feeds it) turns monitoring off with three presses within 3 s and back on with
three more. Two presses, presses spread over more than 4 s, and presses in D, R or N do nothing. In Park the cancel events change
neither the selfdrived state nor its alerts (comma is not engaged there), and the other cancel readers do not run on this car (the
5 s dashcam hold does since kova_tesladashcamimpl_1211, on every car).
KOVA kova_tesladm_1210: 테슬라 HW4.5 — P 에서 오른쪽 휠 3번(3초 안) = DM 끔, 또 3번 = 켬 · 2번·4초 넘김·D/R/N = 0 · P 에서 상태·알림 바뀜 0 ·
다른 cancel 읽는 곳(자동 인게이지·항시 조향·내비 깜빡이·제한속도) 이 차에선 안 돎 — 대시캠 5초는 12/11 부터 모든 차에서 돎."""
from opendbc.car.structs import car
from opendbc.car.tesla.tests.test_tesla_hw45_dm_button_1210 import D, N, P, PRESSED, R, RELEASED, Wheel
from openpilot.kovapilot.bridges.always_lateral_runtime import NOT_LATERAL_EVENTS
from openpilot.kovapilot.bridges.road_limit_sync import road_limit_sync_supported
from openpilot.kovapilot.config.driver_monitoring import DRIVER_MONITORING_CONFIG, DriverMonitoringDisableReason
from openpilot.kovapilot.config.parked_setting import stopped_in_park
from openpilot.kovapilot.config.setting_conditions import openpilot_auto_engage_capable
from openpilot.kovapilot.engagement.dm_session_disable import (DriverMonitoringSessionGesture, SessionDisableContext,
                                                               toggled_session_disabled)
from openpilot.kovapilot.engagement.park_cancel_hold import ParkCancelHold, ParkCancelHoldInputs
from openpilot.kovapilot.navigation.nav_blinker import nav_blinker_output_supported
from openpilot.kovapilot.vehicle.stock_auto_cruise import stock_auto_cruise_flag
from openpilot.cereal import log
from openpilot.selfdrive.car.car_events import CarEvents
from openpilot.selfdrive.selfdrived.events import EVENTS, ET
from openpilot.selfdrive.selfdrived.state import State, StateMachine

EventName = log.OnroadEvent.EventName
STEP_S = 0.02  # the opendbc harness runs 50 Hz
NONE, SESSION = DriverMonitoringDisableReason.NONE, DriverMonitoringDisableReason.SESSION


class Drive:
  """The Tesla HW4.5 Gen2 carstate (opendbc Wheel harness) into the parked three-cancel gesture the way dmonitoringd reads it
  (carState logMonoTime, canValid, parked = stopped in Park with comma not engaged)."""

  def __init__(self):
    self.w = Wheel()
    self.gesture = DriverMonitoringSessionGesture(DRIVER_MONITORING_CONFIG)
    self.reason = NONE
    self.toggles: list[bool] = []
    self.n_events = 0
    self.rets = []
    self.hold(0.5, P, RELEASED)

  def step(self, gear: int, right: int):
    ret = self.w.step(gear, [self.w.frame(1, right)])
    t = self.w.h.t / 1e9
    context = SessionDisableContext(now=t + 0.01, event_time=t, can_valid=ret.canValid, selfdrive_valid=True, selfdrive_enabled=False,
                                    parked=stopped_in_park(ret), dm_lockout=False, dm_alert_three=False, disable_reason=self.reason)
    buttons = [(str(be.type), be.pressed) for be in ret.buttonEvents]
    self.n_events += len(buttons)
    if self.gesture.update(context, buttons):
      disabled = toggled_session_disabled(self.reason)
      self.reason = SESSION if disabled else NONE
      self.toggles.append(disabled)
    self.rets.append(ret)
    return ret

  def hold(self, seconds: float, gear: int = P, right: int = RELEASED) -> None:
    for _ in range(round(seconds / STEP_S)):
      self.step(gear, right)

  def press(self, gear: int = P, length: float = 0.1, gap: float = 0.4) -> None:
    self.hold(length, gear, PRESSED)
    self.hold(gap, gear, RELEASED)


def test_three_presses_in_park_turn_off_then_on():
  d = Drive()
  for _ in range(3):
    d.press()
  assert d.toggles == [True] and d.reason == SESSION
  d.hold(1.0)
  for _ in range(3):
    d.press()
  assert d.toggles == [True, False] and d.reason == NONE
  assert d.n_events == 12  # a press and a release each


def test_two_presses_or_spread_over_4_s_do_nothing():
  d = Drive()
  d.press()
  d.press()
  d.hold(3.5)
  assert d.toggles == []
  for _ in range(3):
    d.press(gap=2.0)  # presses 2.1 s apart: the third one 4.2 s after the first
  assert d.toggles == []
  assert d.n_events == 10


def test_presses_in_drive_reverse_neutral_do_nothing():
  for gear in (D, R, N):
    d = Drive()
    d.hold(0.5, gear)
    for _ in range(3):
      d.press(gear)
    assert d.toggles == [] and d.n_events == 0, gear


def test_presses_around_drive_do_not_combine():
  d = Drive()
  d.press()
  d.hold(0.1, P, PRESSED)  # a second press in Park, held into Drive and released there
  d.hold(0.3, D, PRESSED)
  d.hold(0.3, D, RELEASED)
  d.hold(0.3, P, RELEASED)
  d.press()
  assert d.toggles == []  # two presses before Drive and one after (all within 3 s) are not three
  d.press()
  assert d.toggles == []
  d.press()
  assert d.toggles == [True]  # three presses since Park started again


def _selfdrived(presses: bool):
  """carState in Park into CarEvents and the state machine (selfdrived), with or without three wheel presses"""
  d = Drive()
  for _ in range(3):
    if presses:
      d.press()
    else:
      d.hold(0.5)
  d.hold(0.5)
  CP = d.w.h.CI.CP
  CE = CarEvents(CP)
  stm = StateMachine()
  cc = car.CarControl.new_message()
  out = []
  prev = d.rets[0]
  for cs in d.rets:
    events = CE.update(cs, prev, cc, False, False)
    enabled, active = stm.update(events)
    alerts = sorted((int(name), t) for name in events.names for t in stm.current_alert_types if t in EVENTS.get(name, {}))
    out.append((enabled, active, int(stm.state), alerts, sorted(int(n) for n in events.names if n != EventName.buttonCancel),
                EventName.buttonCancel in events.names))
    prev = cs
  return d, out


def test_park_cancel_events_change_no_state_or_alert():
  d, pressed = _selfdrived(True)
  _, plain = _selfdrived(False)
  assert d.toggles == [True]
  assert len(pressed) == len(plain)
  # the Tesla brand adds buttonCancel (USER_DISABLE, NO_ENTRY) on the press and release frames, like any cancel; disabled in Park
  # with no ENABLE event it changes nothing: the same state, the same alerts (PERMANENT only), the same other events
  assert sum(row[5] for row in pressed) == 6 and sum(row[5] for row in plain) == 0
  assert [row[:5] for row in pressed] == [row[:5] for row in plain]
  assert all(not row[0] and row[2] == int(State.disabled) for row in pressed)
  assert all(ET.ENABLE not in EVENTS.get(name, {}) for row in pressed for name in row[4])


def test_other_cancel_readers_do_not_run_on_this_car():
  d = Drive()
  d.hold(3.5)
  d.hold(6.0, P, PRESSED)
  CP = d.w.h.CI.CP
  assert CP.brand == "tesla" and CP.pcmCruise and not CP.openpilotLongitudinalControl

  def held(brand: str) -> int:
    hold = ParkCancelHold()
    out = []
    for i, cs in enumerate(d.rets):
      t = (i + 1) * STEP_S
      out.append(hold.update(ParkCancelHoldInputs(now=t + 0.01, event_time=t, can_valid=cs.canValid, parked=stopped_in_park(cs),
                                                  cruise_engaged=cs.cruiseState.enabled, brand=brand,
                                                  buttons=tuple((str(be.type), be.pressed) for be in cs.buttonEvents))))
    return sum(out)

  # the cancel held 5 s in Park (dashcam mode): since kova_tesladashcamimpl_1211 this car counts it like Hyundai, from the same carStates
  # KOVA kova_tesladashcamimpl_1211 (janpoo 12/11 12:55:01 '2.A'): 0 -> 1, the right wheel held 5 s in Park switches the dashcam mode (테슬라도 1)
  assert held(CP.brand) == 1
  assert held("hyundai") == 1
  # automatic engagement (openpilot longitudinal or the Hyundai stock automatic cruise), navigation turn signal, road speed limit
  # sync: not on this car; always-on lateral leaves buttonCancel out of its fault events
  assert not openpilot_auto_engage_capable(CP)
  assert not stock_auto_cruise_flag(CP)
  assert not nav_blinker_output_supported(CP)
  assert not road_limit_sync_supported(CP)
  assert EventName.buttonCancel in NOT_LATERAL_EVENTS
