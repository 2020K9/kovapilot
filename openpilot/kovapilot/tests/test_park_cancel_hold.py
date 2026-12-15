"""kova_cancel5sfix_1204 (janpoo 2026-12-04 15:11, 15:41 "추천대로 반영해주고, dashcam 모드는 운전자가 직접 다시 끄기 전까지는
다음 시동 때에도 계속 유지"): cancel held 5 s in Park switches the dashcam mode. The count itself
(engagement/park_cancel_hold.py) and what is saved after it.

KOVA: P에서 취소 5초 판단 시험 — 5.0초에 한 번·4.9초 안 됨·조건이 빠지면 처음부터·운전자 감시 3번 누름과 안 섞임·모든 브랜드(12/11, 전에는 현대·기아만).
"""
import pytest

from opendbc.car.structs import car
from openpilot.kovapilot.config.driver_monitoring import DRIVER_MONITORING_CONFIG, DriverMonitoringDisableReason
from openpilot.kovapilot.config.parked_setting import stopped_in_park
from openpilot.kovapilot.engagement.dm_session_disable import DriverMonitoringSessionGesture, SessionDisableContext
from openpilot.kovapilot.engagement.park_cancel_hold import (CANCEL_ECHO_SECONDS, DASHCAM_MODE_PARAM, HOLD_SECONDS,
                                                             INPUT_FRESHNESS_SECONDS, QUIET_SECONDS,
                                                             ParkCancelHold, ParkCancelHoldInputs, dashcam_mode_after_hold)

PRESS = (("cancel", True),)
RELEASE = (("cancel", False),)
BOUNCE = (("cancel", False), ("cancel", True))
DT = 0.01


def drive(hold, end, events=None, start=0.0, conditions=None, stale=(), requests=(), dm=None):
  """carState every 10 ms from start to end, as selfdrived gets it. events {time: buttonEvents}; conditions {input: value or
  f(t)}; stale: times whose carState is 0.3 s old; requests: times comma asked for a cancel. dm: a driver monitoring gesture
  fed the same carStates the way dmonitoringd does. Returns the times the hold fired (and the gesture, with dm)."""
  events = {round(t, 2): b for t, b in (events or {}).items()}
  conditions = conditions or {}
  requests = sorted(requests)
  fired, dm_fired = [], []
  for i in range(int(round((end - start) / DT)) + 1):
    t = round(start + i * DT, 2)
    while requests and requests[0] <= t + 1e-9:
      request = requests.pop(0)
      if hold is not None:
        hold.record_cancel_request(request)
      if dm is not None:
        dm.record_cancel_request(request)
    values = {"now": t + (0.3 if t in stale else 0.005), "event_time": t, "can_valid": True, "parked": True,
              "cruise_engaged": False, "brand": "hyundai", "buttons": events.get(t, ())}
    values.update({key: (value(t) if callable(value) else value) for key, value in conditions.items()})
    inputs = ParkCancelHoldInputs(**values)
    if hold is not None and hold.update(inputs):
      fired.append(t)
    if dm is not None:
      context = SessionDisableContext(now=inputs.now, event_time=t, can_valid=inputs.can_valid, selfdrive_valid=True,
                                      selfdrive_enabled=False, parked=inputs.parked, dm_lockout=False, dm_alert_three=False,
                                      disable_reason=DriverMonitoringDisableReason.NONE)
      if dm.update(context, list(inputs.buttons)):
        dm_fired.append(t)
  return (fired, dm_fired) if dm is not None else fired


def test_constants_follow_the_driver_monitoring_gesture():
  assert DASHCAM_MODE_PARAM == "KovaDashcamMode"
  assert HOLD_SECONDS == 5.0
  # KOVA kova_tesladashcamimpl_1211 (janpoo 12/11 14:33:09 '모든 차량'): no brand list (was == ("hyundai",)), every brand allowed
  assert all(ParkCancelHoldInputs(now=0.1, event_time=0.0, can_valid=True, parked=True, cruise_engaged=False, brand=brand).allowed()
             for brand in ("hyundai", "tesla", "gm", "honda", "toyota", "mock", ""))
  # the same windows as the parked three-cancel gesture (config/driver_monitoring.py)
  assert QUIET_SECONDS == DRIVER_MONITORING_CONFIG.cancel_window_seconds == 3.0
  assert INPUT_FRESHNESS_SECONDS == DRIVER_MONITORING_CONFIG.input_freshness_seconds
  assert CANCEL_ECHO_SECONDS == DRIVER_MONITORING_CONFIG.cancel_echo_window_seconds
  assert HOLD_SECONDS > QUIET_SECONDS  # a counted press is alone in the gesture's 3 s window


def test_five_seconds_in_park_fires_once():
  assert drive(ParkCancelHold(), 9.5, {4.0: PRESS}) == [9.0]


def test_four_point_nine_seconds_does_not():
  assert drive(ParkCancelHold(), 12.0, {4.0: PRESS, 8.9: RELEASE}) == []
  assert drive(ParkCancelHold(), 12.0, {4.0: PRESS, 8.99: RELEASE}) == []


def test_ten_seconds_held_fires_once_and_a_new_press_counts_again():
  assert drive(ParkCancelHold(), 14.5, {4.0: PRESS}) == [9.0]
  # released after 10 s, a new press later counts again (once per press)
  assert drive(ParkCancelHold(), 25.0, {4.0: PRESS, 14.0: RELEASE, 18.0: PRESS}) == [9.0, 23.0]


@pytest.mark.parametrize("condition", [
  {"parked": False},  # D, N, R, moving, stopped in D with brake hold: test_park_condition_of_the_car
  {"cruise_engaged": True},
  {"can_valid": False},
  {"brand": "gm"}, {"brand": "honda"}, {"brand": "toyota"}, {"brand": "tesla"}, {"brand": "mock"}, {"brand": ""},
])
def test_not_without_every_condition(condition):
  # KOVA kova_tesladashcamimpl_1211 (janpoo 12/11 14:33:09 '모든 차량'): every brand counts like Hyundai (모든 브랜드 = 현대처럼 셈)
  assert drive(ParkCancelHold(), 15.0, {4.0: PRESS}, conditions=condition) == ([9.0] if "brand" in condition else [])


@pytest.mark.parametrize(("state", "expected"), [
  (car.CarState(gearShifter="park", standstill=True, vEgo=0.0, canValid=True), True),
  (car.CarState(gearShifter="drive", standstill=True, vEgo=0.0, canValid=True, brakeHoldActive=True), False),
  (car.CarState(gearShifter="drive", standstill=True, vEgo=0.0, canValid=True), False),
  (car.CarState(gearShifter="drive", standstill=False, vEgo=8.0, canValid=True), False),
  (car.CarState(gearShifter="neutral", standstill=True, vEgo=0.0, canValid=True), False),
  (car.CarState(gearShifter="reverse", standstill=True, vEgo=0.0, canValid=True), False),
  (car.CarState(gearShifter="park", standstill=False, vEgo=0.0, canValid=True), False),
  (car.CarState(gearShifter="park", standstill=True, vEgo=0.2, canValid=True), False),
])
def test_park_condition_of_the_car(state, expected):
  parked = stopped_in_park(state)
  assert parked is expected
  assert drive(ParkCancelHold(), 10.0, {4.0: PRESS}, conditions={"parked": parked}) == ([9.0] if expected else [])


@pytest.mark.parametrize("leave", [
  {"parked": lambda t: not 6.0 <= t < 6.5},  # into D and back to Park while holding
  {"cruise_engaged": lambda t: 6.0 <= t < 6.02},
  {"can_valid": lambda t: t != 6.0},
  {"brand": lambda t: "hyundai" if t != 6.0 else "gm"},
])
def test_a_missing_condition_starts_it_over(leave):
  # still held after it: no new press, no count
  # KOVA kova_tesladashcamimpl_1211 (janpoo 12/11 14:33:09 '모든 차량'): another brand is no missing condition, the count goes on
  assert drive(ParkCancelHold(), 15.0, {4.0: PRESS}, conditions=leave) == ([9.0] if "brand" in leave else [])
  # a new press 3 s after the conditions are back counts from that press
  assert drive(ParkCancelHold(), 20.0, {4.0: PRESS, 7.0: RELEASE, 10.0: PRESS}, conditions=leave) == [15.0]


def test_late_carstate_starts_it_over():
  assert drive(ParkCancelHold(), 15.0, {4.0: PRESS}, stale=(6.0,)) == []
  # a carState just inside the freshness still counts
  hold = ParkCancelHold()
  assert drive(hold, 9.5, {4.0: PRESS}, conditions={"now": lambda t: t + INPUT_FRESHNESS_SECONDS - 0.01}) == [9.0]


def test_release_bounce_and_other_buttons_start_it_over():
  # released in between: a press of its own is needed
  assert drive(ParkCancelHold(), 15.0, {4.0: PRESS, 6.0: RELEASE}) == []
  # a bounce (release then press in one carState) 4 s into the hold: the count starts over from it
  assert drive(ParkCancelHold(), 14.5, {4.0: PRESS, 8.0: BOUNCE}) == [13.0]
  # a bounce 2 s into the hold is a second cancel press within 3 s: not counted (as two presses of the gesture)
  assert drive(ParkCancelHold(), 15.0, {4.0: PRESS, 6.0: BOUNCE}) == []
  # another button while held
  for other in ((("mainCruise", True),), (("gapAdjustCruise", False),), (("accelCruise", True),), (("unknown", True),)):
    assert drive(ParkCancelHold(), 15.0, {4.0: PRESS, 6.0: other}) == [], other


def test_press_held_into_park_or_after_a_restart_does_not_count():
  # pressed in D, Park from 2 s on, held for 13 s
  assert drive(ParkCancelHold(), 15.0, {1.0: PRESS}, conditions={"parked": lambda t: t >= 2.0}) == []
  # a new start (the onroad cycle): card reports the held button as a new press in its first carStates
  assert drive(ParkCancelHold(), 15.0, {0.0: PRESS}) == []
  assert drive(ParkCancelHold(), 15.0, {0.05: PRESS}) == []
  assert drive(ParkCancelHold(), 15.0, {2.99: PRESS}) == []
  assert drive(ParkCancelHold(), 15.0, {3.0: PRESS}) == []
  # once the conditions held more than 3 s, a press counts
  assert drive(ParkCancelHold(), 15.0, {3.5: PRESS}) == [8.5]


def test_comma_cancel_echo_is_not_counted():
  assert drive(ParkCancelHold(), 15.0, {4.0: PRESS}, requests=(3.9,)) == []
  assert drive(ParkCancelHold(), 15.0, {4.0: PRESS}, requests=(4.0 - CANCEL_ECHO_SECONDS - 0.02,)) == [9.0]
  # a request stamped just after the press, seen before it (carControl and carState come on different sockets)
  hold = ParkCancelHold()
  drive(hold, 3.99)
  hold.record_cancel_request(4.1)
  assert drive(hold, 15.0, {4.0: PRESS}, start=4.0) == []


def test_time_backwards_and_bad_times_start_it_over():
  hold = ParkCancelHold()
  assert drive(hold, 7.0, {4.0: PRESS}) == []
  base = {"now": 6.0, "can_valid": True, "parked": True, "cruise_engaged": False, "brand": "hyundai"}
  assert not hold.update(ParkCancelHoldInputs(event_time=5.9, **base))  # back in time
  assert hold.press_time is None and hold.quiet_since is None
  for bad in (float("nan"), float("inf")):
    hold = ParkCancelHold()
    drive(hold, 7.0, {4.0: PRESS})
    assert not hold.update(ParkCancelHoldInputs(event_time=bad, **{**base, "now": 7.01}))
    assert hold.press_time is None
  # now before the carState time (negative age) is not fresh
  hold = ParkCancelHold()
  assert drive(hold, 15.0, {4.0: PRESS}, conditions={"now": lambda t: t - 0.01 if t == 6.0 else t + 0.005}) == []


def test_the_same_carstate_again_is_not_a_new_press():
  # selfdrived reuses the last carState when none came in 20 ms: its buttonEvents are not seen twice
  hold = ParkCancelHold()
  base = {"can_valid": True, "parked": True, "cruise_engaged": False, "brand": "hyundai"}
  drive(hold, 3.5)
  assert not hold.update(ParkCancelHoldInputs(now=3.51, event_time=3.51, buttons=PRESS, **base))
  assert not hold.update(ParkCancelHoldInputs(now=3.52, event_time=3.52, buttons=RELEASE, **base))
  assert not hold.update(ParkCancelHoldInputs(now=3.53, event_time=3.51, buttons=PRESS, **base))  # old message: back in time
  hold = ParkCancelHold()
  drive(hold, 3.5)
  assert not hold.update(ParkCancelHoldInputs(now=3.51, event_time=3.51, buttons=PRESS, **base))
  press = hold.press_time
  assert not hold.update(ParkCancelHoldInputs(now=3.6, event_time=3.51, buttons=PRESS, **base))
  assert hold.press_time == press == 3.51


@pytest.mark.parametrize(("events", "dm_expected", "hold_expected"), [
  # three quick presses within 3 s: the driver monitoring gesture, no dashcam
  ({4.0: PRESS, 4.2: RELEASE, 5.0: PRESS, 5.2: RELEASE, 6.0: PRESS, 6.2: RELEASE}, [6.0], []),
  # two quick presses, the third held 6 s: the gesture at the third press, the hold not counted
  ({4.0: PRESS, 4.2: RELEASE, 5.0: PRESS, 5.2: RELEASE, 6.0: PRESS, 12.0: RELEASE}, [6.0], []),
  # one press, a second held: no gesture (two presses), no dashcam (pressed 1 s after the first)
  ({4.0: PRESS, 4.2: RELEASE, 5.0: PRESS, 11.0: RELEASE}, [], []),
  # one hold of 6 s: one press for the gesture, the dashcam hold
  ({4.0: PRESS, 10.0: RELEASE}, [], [9.0]),
  # the hold, then two quick presses: the hold is alone in the gesture window, no gesture
  ({4.0: PRESS, 9.5: RELEASE, 10.0: PRESS, 10.2: RELEASE, 11.0: PRESS, 11.2: RELEASE}, [], [9.0]),
])
def test_never_mixed_with_the_driver_monitoring_gesture(events, dm_expected, hold_expected):
  dm = DriverMonitoringSessionGesture(DRIVER_MONITORING_CONFIG)
  fired, dm_fired = drive(ParkCancelHold(), 16.0, events, dm=dm)
  assert (fired, dm_fired) == (hold_expected, dm_expected)
  # the gesture gives the same alone, without the hold beside it
  dm_alone = DriverMonitoringSessionGesture(DRIVER_MONITORING_CONFIG)
  assert drive(None, 16.0, events, dm=dm_alone)[1] == dm_fired
  assert not (fired and dm_fired)


@pytest.mark.parametrize(("dashcam_mode", "passive", "saved"), [
  (False, False, True),  # turn it on
  (True, True, False),  # turn it off
  (True, False, False),
  (False, True, None),  # already a dashcam for another reason (openpilot switch off, dashcam only car): nothing
])
def test_what_is_saved_after_the_hold(dashcam_mode, passive, saved):
  assert dashcam_mode_after_hold(dashcam_mode, passive) is saved
