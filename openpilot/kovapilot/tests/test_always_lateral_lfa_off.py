"""KOVA LFA button and the three cluster LFA states (kova_clustate_1129, janpoo 11/29 22:06):
steering active = green, steering paused = gray, steering off with the LFA button = hidden, also while cruise is engaged
(cruise then drives without steering), and the next LFA press turns it on again (green). A new cruise engagement turns the
steering on again like any steering that is off (vault 10-Rules/FEATURE_DEFINITIONS.md 11/29 15:27-15:33: "크루즈가 켜질 때
조향이 꺼져 있으면 같이 켠다"; sunnypilot MADS: LFA with cruise engaged = manualSteeringRequired).

KOVA: LFA 버튼으로 끄면 크루즈 중에도 조향 꺼짐(계기판 LFA 숨김), 다시 누르거나 크루즈를 새로 켜면 켜짐(녹색)."""
from types import SimpleNamespace

from openpilot.cereal import custom, log
from openpilot.kovapilot.bridges.always_lateral_runtime import steering_requested
from openpilot.kovapilot.tests.test_always_lateral_runtime import Drive, _cp

EventName = log.OnroadEvent.EventName


def _cruise_drive():
  d = Drive()
  d.enabled = True
  d.step()  # cruise engagement arms always-on lateral
  assert d.rt.engaged and not d.rt.driver_off
  return d


def test_lfa_with_cruise_engaged_turns_steering_off_and_on():
  d = _cruise_drive()
  assert d.step(lfa=True) == [EventName.alwaysLateralDisengaged]
  assert d.rt.driver_off and not d.rt.engaged and not d.rt.active
  assert d.step(n=50) == []
  assert d.rt.driver_off
  assert d.step(lfa=True) == [EventName.alwaysLateralEngaged]
  assert d.rt.engaged and d.rt.active and not d.rt.driver_off


def test_new_cruise_engagement_turns_steering_on_again():
  d = _cruise_drive()
  d.step(lfa=True)
  d.enabled = False  # brake ends cruise
  assert d.step(n=10) == []
  assert d.rt.driver_off and not d.rt.engaged  # hidden while cruise is off too
  d.enabled = True  # SET, pedal resume or automatic cruise
  d.step()
  assert d.rt.engaged and d.rt.active and not d.rt.driver_off


def test_lfa_on_without_cruise_after_driver_off():
  d = _cruise_drive()
  d.step(lfa=True)
  d.enabled = False
  d.step()
  assert d.step(lfa=True) == [EventName.alwaysLateralEngaged]  # without cruise: always-on lateral alone, green
  assert d.rt.engaged and d.rt.active and not d.rt.driver_off


def test_lfa_off_without_cruise():
  d = Drive()
  assert d.step(lfa=True) == [EventName.alwaysLateralEngaged]
  assert not d.rt.driver_off
  assert d.step(lfa=True) == [EventName.alwaysLateralDisengaged]
  assert d.rt.driver_off
  assert d.step(n=20) == []
  assert d.rt.driver_off and not d.rt.engaged
  assert d.step(lfa=True) == [EventName.alwaysLateralEngaged]
  assert not d.rt.driver_off


def test_refused_lfa_on_keeps_it_off():
  d = _cruise_drive()
  d.step(lfa=True)
  d.enabled = False
  d.step()
  assert d.step(EventName.seatbeltNotLatched, lfa=True) == []  # an entry block refuses the request
  assert d.rt.driver_off and not d.rt.engaged


def test_pause_is_not_a_driver_off():
  # regen braking pauses steering (gray), it is not a driver off (hidden); the driver's steering is no pause at all
  # (kova_handover_1201, janpoo 12/01 21:33: before it paused too)
  d = _cruise_drive()
  d.cs.steeringPressed = True
  d.step(n=5)
  assert d.rt.active and d.rt.engaged and not d.rt.driver_off
  d.cs.steeringPressed = False
  d.cs.regenBraking = True
  d.step(n=5)
  assert not d.rt.active and d.rt.engaged and not d.rt.driver_off
  d.cs.regenBraking = False
  d.step(n=100)
  assert d.rt.active and not d.rt.driver_off


def test_lfa_button_not_read_on_can_cars():
  d = Drive(_cp(canfd=False, model="hyundai", steer="torque"))
  d.enabled = True
  d.step()
  d.step(lfa=True)
  assert not d.rt.driver_off


def test_steering_requested():
  def ss(active, driver_off, always_active):
    return SimpleNamespace(active=active, alwaysOnLateralDriverOff=driver_off, alwaysOnLateralActive=always_active)
  assert steering_requested(ss(True, False, False))  # cruise steers
  assert not steering_requested(ss(True, True, False))  # LFA button off: cruise without steering
  assert steering_requested(ss(False, False, True))  # always-on lateral alone
  assert not steering_requested(ss(False, False, False))
  assert not steering_requested(ss(False, True, False))


def test_selfdrive_state_field_default_off():
  msg = custom.KovaSelfdriveState.new_message()  # kova_up10_1215 5부 B: our selfdriveState fields are kovaSelfdriveState's
  assert msg.alwaysOnLateralDriverOff is False
  msg.alwaysOnLateralDriverOff = True
  assert steering_requested(SimpleNamespace(active=True, alwaysOnLateralDriverOff=msg.alwaysOnLateralDriverOff,
                                            alwaysOnLateralActive=False)) is False
