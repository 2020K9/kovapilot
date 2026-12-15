"""Automatic engagement: comma engaging by itself plays no engage sound (janpoo 12/02 15:36, A).

With the automatic cruise on, comma engages again by itself at the brake release, at an accelerator press and at the
first start after Drive: these engagements play no engage sound. The driver's own SET/RES or MAIN press keeps the engage
sound, also when it comes in the same step as an automatic request. The disengage sounds (11/28: none at the brake with
the automatic cruise, kept at the cancel button, the accelerator and regen) and every warning stay as they are; only the
engage sound changes, not when it engages or disengages.
"""
import copy

import pytest
from opendbc.car.structs import car

from openpilot.cereal import log
from openpilot.kovapilot.bridges.auto_engage_runtime import QUIET_ENGAGE_ALERT_TYPES, without_engage_sound
from openpilot.kovapilot.tests.test_auto_engage import DRIVE_WAIT_STEPS
from openpilot.kovapilot.tests.test_auto_engage_brake_sound import Drive
from openpilot.kovapilot.tests.test_main_cruise import IONIQ9_FLAGS
from openpilot.selfdrive.selfdrived.events import ET, EVENTS, Alert, AlertSize, AlertStatus, AudibleAlert, Priority, VisualAlert

EventName = log.OnroadEvent.EventName
ButtonType = car.CarState.ButtonEvent.Type


def _sounds(d, steps=5):
  out = []
  for _ in range(steps):
    assert d.step()
    out.append(d.sound())
  return out


def _cancel(d):
  d.cs.buttonEvents = [car.CarState.ButtonEvent(type=ButtonType.cancel, pressed=True)]
  assert not d.step(EventName.buttonCancel)
  assert d.sound() == AudibleAlert.disengage  # unchanged (11/28)
  d.cs.buttonEvents = []
  assert not d.step()


def _set_release(d, button, *events):
  # the release of the driver's SET-/RES+ press: card raises buttonEnable (opendbc update_button_enable)
  d.cs.buttonEvents = [car.CarState.ButtonEvent(type=button, pressed=False)]
  engaged = d.step(EventName.buttonEnable, *events)
  d.cs.buttonEvents = []
  return engaged


def test_accelerator_resume_plays_no_engage_sound(monkeypatch, tmp_path):
  d = Drive(monkeypatch, tmp_path)
  # braking with the wheel at 75 degrees: the release does not engage again (kova_brakeblinker_1204: before, a turn signal
  # on kept it from engaging, as in carrot; it no longer does), the next accelerator press does
  d.cs.steeringAngleDeg = 75.0
  sounds, _ = d.brake()
  assert sounds == [AudibleAlert.none] * len(sounds)
  d.cs.brakePressed = False
  assert not d.step()
  d.cs.steeringAngleDeg = 0.0
  assert not d.step()
  d.cs.gasPressed = True
  assert d.step()
  assert d.sound() == AudibleAlert.none
  assert AudibleAlert.engage not in _sounds(d)


def test_first_automatic_start_plays_no_engage_sound(monkeypatch, tmp_path):
  d = Drive(monkeypatch, tmp_path, engage=False, gear="park")
  # the departure from Park, then the accelerator press starts the cruise
  d.cs.gearShifter = "drive"
  d.cs.standstill = False
  d.cs.vEgo = d.cs.vEgoCluster = 15.0
  for _ in range(DRIVE_WAIT_STEPS):  # KOVA kova_drive20s_1207: the 20 s wait in Drive (janpoo 12/07 19:33 1 = A)
    d.step()
  for _ in range(11):
    assert not d.step()
  d.cs.gasPressed = True
  assert d.step()
  assert d.sound() == AudibleAlert.none
  assert AudibleAlert.engage not in _sounds(d)


@pytest.mark.parametrize("button", [ButtonType.accelCruise, ButtonType.decelCruise])
def test_driver_set_or_resume_keeps_the_engage_sound(monkeypatch, tmp_path, button):
  d = Drive(monkeypatch, tmp_path)
  _cancel(d)
  assert _set_release(d, button)
  assert d.sound() == AudibleAlert.engage


def test_driver_set_with_the_automatic_cruise_off_keeps_the_engage_sound(monkeypatch, tmp_path):
  d = Drive(monkeypatch, tmp_path, auto_engage=False)
  _cancel(d)
  assert _set_release(d, ButtonType.decelCruise)
  assert d.sound() == AudibleAlert.engage


def test_driver_main_press_keeps_the_engage_sound(monkeypatch, tmp_path):
  # MAIN start (janpoo 11/29 19:50): the driver's MAIN press turns the cruise on at the release
  d = Drive(monkeypatch, tmp_path, flags=IONIQ9_FLAGS, engage=False)
  d.cs.buttonEvents = [car.CarState.ButtonEvent(type=ButtonType.mainCruise, pressed=True)]
  assert not d.step()
  d.cs.buttonEvents = [car.CarState.ButtonEvent(type=ButtonType.mainCruise, pressed=False)]
  assert d.step()
  d.cs.buttonEvents = []
  assert d.sound() == AudibleAlert.engage


def test_driver_set_in_the_same_step_as_the_brake_release_keeps_the_engage_sound(monkeypatch, tmp_path):
  d = Drive(monkeypatch, tmp_path)
  d.brake()
  d.cs.brakePressed = False
  # the release would engage again by itself; the driver's SET release in the same step makes it the driver's
  assert _set_release(d, ButtonType.decelCruise)
  assert d.sound() == AudibleAlert.engage


def test_disengage_sounds_unchanged_around_the_quiet_resume(monkeypatch, tmp_path):
  d = Drive(monkeypatch, tmp_path)
  d.brake()
  d.cs.brakePressed = False
  assert d.step()
  assert d.sound() == AudibleAlert.none
  # the cancel button after a quiet resume still plays the disengage sound
  _cancel(d)


def test_without_engage_sound_only_touches_the_engage_sound():
  assert QUIET_ENGAGE_ALERT_TYPES == {f"buttonEnable/{ET.ENABLE}"}
  button = copy.copy(EVENTS[EventName.buttonEnable][ET.ENABLE])
  button.alert_type = f"buttonEnable/{ET.ENABLE}"
  pcm = copy.copy(EVENTS[EventName.pcmEnable][ET.ENABLE])
  pcm.alert_type = f"pcmEnable/{ET.ENABLE}"
  warning = Alert("TAKE CONTROL", "", AlertStatus.critical, AlertSize.full, Priority.HIGHEST, VisualAlert.fcw,
                  AudibleAlert.warningSoft, 2.)
  warning.alert_type = f"fcw/{ET.PERMANENT}"
  quiet = without_engage_sound([button, pcm, warning])
  assert [a.audible_alert for a in quiet] == [AudibleAlert.none, AudibleAlert.engage, AudibleAlert.warningSoft]
  assert quiet[0].alert_text_1 == button.alert_text_1 and quiet[0].visual_alert == button.visual_alert
  # the shared alert definitions are not changed
  assert EVENTS[EventName.buttonEnable][ET.ENABLE].audible_alert == AudibleAlert.engage
  assert button.audible_alert == AudibleAlert.engage
