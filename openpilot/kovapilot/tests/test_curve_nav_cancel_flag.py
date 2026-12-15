"""The curve slowdown and the navigation turn slowdown without the carControl cruise cancel flag (janpoo 12/01 12:52,
kovapilot/bridges/curve_runtime.py, nav_turn_runtime.py).

controlsd sets carControl.cruiseControl.cancel = cruiseState.enabled and (not enabled or not pcmCruise): on a car without
PCM cruise (IONIQ 9, openpilot longitudinal) it is true the whole time openpilot longitudinal drives (log 7b5: 5,979 of
5,979 engaged frames), so both slowdowns were never eligible there. The launch had the same condition taken out on 11/30
(launch_runtime.py). Disengaged they still end: the cruise speed (camera_runtime.camera_cruise_speed) is None then.
"""
from types import SimpleNamespace

import pytest

from openpilot.kovapilot.bridges.camera_runtime import camera_cruise_speed
from openpilot.kovapilot.bridges.curve_runtime import CURVE_INPUTS, CurveRuntime
from openpilot.kovapilot.bridges.nav_turn_runtime import NavTurnRuntime
from openpilot.kovapilot.longitudinal.curve_slowdown import CurveLimits

NOW = 10_000_000_000
LIMITS = CurveLimits(decel_mps2=1.2, jerk_mps3=0.6, response_s=0.5, min_turn_speed_mps=3.0)


class SM(dict):
  def __init__(self, items):
    super().__init__(items)
    self.logMonoTime = dict.fromkeys(CURVE_INPUTS, NOW)
    self.checks = True

  def all_checks(self, services=None):
    return self.checks


def _sm(*, engaged=True, cancel_flag=True, v=20.0, standstill=False, brake=False, gas=False, cancel_press=False):
  # carControl as controlsd makes it on a car without PCM cruise while openpilot longitudinal drives: cancel true
  cs = SimpleNamespace(vEgo=v, aEgo=0.0, standstill=standstill, canValid=True, vCruise=80.0, gasPressed=gas,
                       brakePressed=brake,
                       buttonEvents=[SimpleNamespace(type="cancel", pressed=True)] if cancel_press else [])
  cc = SimpleNamespace(enabled=engaged, longActive=engaged,
                       cruiseControl=SimpleNamespace(cancel=cancel_flag, override=False))
  return SM({"carState": cs, "carControl": cc, "controlsState": SimpleNamespace(forceDecel=False, longControlState="pid" if engaged else "off"),
             "selfdriveState": SimpleNamespace(enabled=engaged, active=engaged), "modelV2": SimpleNamespace()})


def _eligible(runtime, sm):
  cruise = camera_cruise_speed(sm, 161.0, 255.0, 1 / 3.6)
  return cruise is not None and runtime.eligible(sm, NOW, cruise)


@pytest.mark.parametrize("runtime", (CurveRuntime, NavTurnRuntime))
def test_engaged_with_the_controlsd_cancel_flag_is_eligible(runtime):
  # before: never eligible on this car (cancel flag true all the time openpilot longitudinal drives)
  rt = runtime(LIMITS)
  assert _eligible(rt, _sm(cancel_flag=True))
  assert _eligible(rt, _sm(cancel_flag=False))


@pytest.mark.parametrize("runtime", (CurveRuntime, NavTurnRuntime))
@pytest.mark.parametrize("change", ("disengaged", "brake", "gas", "cancel_press", "standstill", "slow", "stale"))
def test_still_ends_without_openpilot_longitudinal_or_moving(runtime, change):
  kwargs = {"disengaged": {"engaged": False}, "brake": {"brake": True}, "gas": {"gas": True}, "cancel_press": {"cancel_press": True},
            "standstill": {"standstill": True, "v": 0.0}, "slow": {"v": 2.0}}.get(change, {})
  sm = _sm(**kwargs)
  if change == "stale":
    sm.logMonoTime["carControl"] = 0
  assert not _eligible(runtime(LIMITS), sm)
