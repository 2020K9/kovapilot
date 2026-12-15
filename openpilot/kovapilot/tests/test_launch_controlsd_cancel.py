"""The launch and leaving a turn with carControl as controlsd makes it (janpoo 11/30 21:57 1A).

controlsd sets carControl.cruiseControl.cancel = cruiseState.enabled and (not enabled or not pcmCruise), so on a car
without PCM cruise (janpoo's IONIQ 9, the only cars the launch runs on) it is on while engaged (log 7b5: 5,979 of 5,979
engaged frames). The launch check had it, so the launch and leaving a turn never ran on the car (7b5 3043 s: 220 of 220
calls off by it alone); the tests left it off. These drives set it on; the old check fails them."""
from pathlib import Path

import pytest

from openpilot.common.realtime import DT_MDL
from openpilot.kovapilot.bridges.launch_runtime import LaunchRuntime
from openpilot.kovapilot.config.personality_weights import LAUNCH_PROFILE
from openpilot.kovapilot.tests.test_launch_profile import (DT_NS, LEVELS, P, assert_level_1_as_before_apart_from_the_confirm, level_1_drive,
                                                         planner_drive)
from openpilot.kovapilot.tests.test_personality_cruise_accel import as_before
from openpilot.kovapilot.tests.test_turn_accel_planner import STRAIGHT_S, corner_drive, kph, level_cap, make_inputs

CONTROLSD = Path(__file__).resolve().parents[2] / "selfdrive" / "controls" / "controlsd.py"


def test_the_drives_use_the_controlsd_cancel_flag():
  # the value these drives give carControl comes from this line; if it changes, the drives must follow it
  line = "CC.cruiseControl.cancel = CS.cruiseState.enabled and (not CC.enabled or not self.CP.pcmCruise)"
  assert line in CONTROLSD.read_text()
  for pcm in (False, True):
    sm = make_inputs(0.0)
    sm["carState"].cruiseState.enabled = True
    sm["carControl"].cruiseControl.cancel = sm["carState"].cruiseState.enabled and (not sm["carControl"].enabled or not pcm)
    assert sm["carControl"].cruiseControl.cancel == (not pcm)


@pytest.mark.parametrize("level", LEVELS)
def test_launch_keeps_the_level_cap_with_the_cancel_flag(level):
  rows = planner_drive(level)  # the cancel flag on, as controlsd sends it on this car
  peak = max(a for t, v, a, *_ in rows if v < kph(20))
  assert peak <= LAUNCH_PROFILE[level].accel_cap + 1e-6


def test_level_4_launch_is_slower_than_before_and_level_1_is_as_before(monkeypatch):
  # level 4: at most 1.3 m/s^2 to 20 km/h (1.1 before kova_accelup_1207, 0.9 before kova_launchaccel_1205), the planner
  # without the launch reaches 2.0.
  # kova_personaccel_1204: the level 4 cruise candidate itself now stops at 1.3 (1.1 before kova_accelup_1207, 0.9 at first) up
  # to 40 km/h, so 'before' is the
  # planner without the launch and with the cruise limits of before (as_before); the thresholds are unchanged.
  new = planner_drive(P.moreRelaxed)
  with as_before(monkeypatch):
    base = planner_drive(P.moreRelaxed, launch=False)
  assert max(a for t, v, a, *_ in new if v < kph(20)) <= 1.3 + 1e-6
  assert max(a for t, v, a, *_ in base if v < kph(20)) > 1.5
  # level 1 (kova_standrelease_1208, janpoo 2026-12-08 12:43:25 '2. C'): as before apart from the 0.5 s standing confirm and the catch-up
  rows, calls = level_1_drive(monkeypatch)
  assert_level_1_as_before_apart_from_the_confirm(rows, calls, planner_drive(P.aggressive, launch=False))


@pytest.mark.parametrize("level", (P.standard, P.relaxed, P.moreRelaxed))
def test_leaving_a_turn_is_limited_with_the_cancel_flag(level):
  new, base = corner_drive(level), corner_drive(level, launch=False)
  after = [(v, a) for t, v, a, turning, _ in new if t >= 3.0 + STRAIGHT_S + DT_MDL and v < kph(40)]
  assert after
  assert all(a <= level_cap(level, v) + 1e-6 for v, a in after)
  assert new != base


def runtime_inputs():
  sm = make_inputs(0.0)  # standing in Drive, engaged with openpilot longitudinal
  sm["carState"].cruiseState.enabled = True
  sm["carControl"].cruiseControl.cancel = True  # as controlsd sends it without PCM cruise
  sm["selfdriveState"].personality = P.moreRelaxed
  return sm


def constrain(runtime, sm, now, target=1.0):
  sm.logMonoTime.update(dict.fromkeys(sm, now))
  return runtime.constrain(sm, now_ns=now, reset_state=False, should_stop=False, target_accel=target, previous_accel=0.0,
                           dt=DT_MDL)


@pytest.mark.parametrize("change", ("disengaged", "inactive", "long_inactive", "brake", "gas", "neutral"))
def test_off_and_driver_inputs_still_end_it_at_once(change):
  runtime = LaunchRuntime()
  runtime.select(P.moreRelaxed)
  sm = runtime_inputs()
  now = 1_000_000_000
  # kova_standrelease_1208 (janpoo 2026-12-08 12:43:25 '1. A'): standing, the 0.5 s confirm first (the target as it comes in, the stop)
  for _ in range(LAUNCH_PROFILE[P.moreRelaxed].stand_release_confirm_ns // DT_NS):
    assert constrain(runtime, sm, now) == (1.0, True)
    now += DT_NS
  # the launch runs with the cancel flag on: rises at once (no start hold since kova_relaunch_1207), stop request under 0.1 m/s^2
  assert constrain(runtime, sm, now) == (LAUNCH_PROFILE[P.moreRelaxed].jerk * DT_MDL, True)
  if change == "disengaged":
    sm["carControl"].enabled = False
  elif change == "inactive":
    sm["selfdriveState"].active = False
  elif change == "long_inactive":
    sm["carControl"].longActive = False
  elif change == "brake":
    sm["carState"].brakePressed = True
  elif change == "gas":
    sm["carState"].gasPressed = True
  else:
    sm["carState"].gearShifter = "neutral"
  assert constrain(runtime, sm, now + DT_NS) == (1.0, False)  # as the planner says
