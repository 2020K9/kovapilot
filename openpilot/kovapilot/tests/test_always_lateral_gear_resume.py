"""Always-on lateral over a gear change (11/29 drive, janpoo 11/29 definitions).

sunnypilot MADS pauses lateral silently in wrongGear/reverseGear and resumes it (sunnypilot/mads/mads.py:128-133,
state.py paused); carrot steers whenever the gear is a driving gear (selfdrive/controls/controlsd.py
lateral_control_allowed). A gear change to N, P or R alone pauses always-on lateral and it resumes back in Drive,
whatever the automatic cruise setting (janpoo 11/29; before only with the automatic engagement on). A real fault at the
same moment still turns it off and warns.

자동 크루즈 설정과 상관없이 N·P·R로 바꾸면 항시 조향이 꺼지지 않고 멈췄다가 D에서 다시 조향한다.
"""
import pytest

from openpilot.cereal import log
from openpilot.kovapilot.tests.test_always_lateral_runtime import Drive

EventName = log.OnroadEvent.EventName
GEARS = ["neutral", "park", "reverse"]


def _resuming_drive():
  d = Drive()
  d.cruise_engage_then_cancel()
  assert d.rt.engaged and d.rt.active
  return d


@pytest.mark.parametrize("gear", GEARS)
def test_gear_change_pauses_and_drive_resumes(gear):
  d = _resuming_drive()
  d.cs.gearShifter = gear
  events = (EventName.wrongGear, EventName.reverseGear) if gear == "reverse" else (EventName.wrongGear,)
  assert d.step(*events, n=100) == []
  assert d.rt.engaged and not d.rt.active
  d.cs.gearShifter = "drive"
  assert d.step(n=5) == []
  assert d.rt.engaged and d.rt.active


def test_park_reverse_drive_sequence_keeps_it():
  d = _resuming_drive()
  for gear, events in (("neutral", (EventName.wrongGear,)), ("reverse", (EventName.wrongGear, EventName.reverseGear)),
                       ("neutral", (EventName.wrongGear,)), ("park", (EventName.wrongGear,))):
    d.cs.gearShifter = gear
    assert d.step(*events, n=20) == []
    assert not d.rt.active
  d.cs.gearShifter = "drive"
  assert d.step() == []
  assert d.rt.active


@pytest.mark.parametrize("gear", GEARS)
# the driver's door is no fault since janpoo 11/30: stopped it pauses too (test_driver_condition.py)
@pytest.mark.parametrize("fault", [EventName.controlsMismatch, EventName.canError, EventName.steerUnavailable])
def test_real_fault_at_the_gear_change_still_turns_it_off(gear, fault):
  d = _resuming_drive()
  d.cs.gearShifter = gear
  assert d.step(EventName.wrongGear, fault) == [EventName.alwaysLateralUnavailable]
  assert not d.rt.engaged


def test_lfa_press_in_park_still_turns_it_off():
  d = _resuming_drive()
  d.cs.gearShifter = "park"
  d.step(EventName.wrongGear, n=5)
  assert d.step(EventName.wrongGear, lfa=True) == [EventName.alwaysLateralDisengaged]
  assert not d.rt.engaged


def test_the_gear_change_pauses_whatever_the_automatic_cruise_setting():
  # janpoo 11/29: always a pause (before 11/29 without the automatic engagement it turned it off)
  d = Drive()
  d.cruise_engage_then_cancel()
  d.cs.gearShifter = "park"
  assert d.step(EventName.wrongGear) == []
  assert d.rt.engaged and not d.rt.active
  d.cs.gearShifter = "drive"
  assert d.step(n=5) == []
  assert d.rt.engaged and d.rt.active
