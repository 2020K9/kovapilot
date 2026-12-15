"""Leaving a turn by driving personality in the planner (janpoo 2026-11-30 1A, 2A, 3), closed loop, and the curve or
navigation turn speed cap that stops counting under 3 m/s. Uses only names that existed before the change, so it also
shows what the planner did before (the turn limit is computed here)."""
from math import sqrt

import numpy as np
import pytest
from opendbc.car.structs import car

from openpilot.cereal import log
from openpilot.common.realtime import DT_MDL
from openpilot.kovapilot.bridges.launch_runtime import LaunchRuntime
from openpilot.kovapilot.tests.test_camera_runtime import planner_inputs
from openpilot.selfdrive.controls.lib.longitudinal_planner import J_CRUISE_BP, J_CRUISE_VALS, LongitudinalPlanner

P = log.LongitudinalPersonality
LEVELS = (P.aggressive, P.standard, P.relaxed, P.moreRelaxed)
DT_NS = int(DT_MDL * 1e9)
CAPS = {P.aggressive: 2.0, P.standard: 1.6, P.relaxed: 1.2, P.moreRelaxed: 0.9}
JERKS = {P.aggressive: None, P.standard: 1.6, P.relaxed: 1.0, P.moreRelaxed: 0.6}
STRAIGHT_S = 0.5  # the turn ends after this long straight


def kph(value):
  return value / 3.6


def level_cap(level, v):
  return float(np.interp(v, (kph(20), kph(40)), (CAPS[level], 2.0)))


class Inputs(dict):
  def all_checks(self, services=None):
    return True


def make_inputs(v0):
  sm = Inputs(planner_inputs(vEgo=v0, vCruise=60.0, standstill=v0 < 0.01, gearShifter="drive"))
  sm["carControl"].enabled = True
  sm["selfdriveState"].active = True
  # carControl as controlsd makes it (controlsd.py: cancel = cruiseState.enabled and (not enabled or not pcmCruise)):
  # without PCM cruise the cancel flag is on while engaged (log 7b5); before 11/30 21:57 these drives left it off
  sm["carState"].cruiseState.enabled = True
  sm["carControl"].cruiseControl.cancel = True  # pcmCruise=False below
  sm.valid = dict.fromkeys(sm, True)
  sm.alive = dict.fromkeys(sm, True)
  sm.logMonoTime = {}
  return sm


def corner_drive(level, *, launch=True, v0=None, radius=15.0, turn_s=3.0, seconds=12.0, model_accel=2.0, lead=None):
  """Closed loop through a turn of `radius` m for `turn_s` s, then straight; the planner output becomes the car's
  acceleration after 0.2 s. Returns per frame (t, v, a, turning, d)."""
  v0 = kph(15) if v0 is None else v0
  cp = car.CarParams.new_message(openpilotLongitudinalControl=True, pcmCruise=False, longitudinalActuatorDelay=0.2)
  planner = LongitudinalPlanner(cp, init_v=v0)
  runtime = LaunchRuntime() if launch else None
  sm = make_inputs(v0)
  v, x = v0, 0.0
  pipe = [0.0] * 4
  rows = []
  for i in range(int(seconds / DT_MDL)):
    t = i * DT_MDL
    now = 1_000_000_000 + i * DT_NS
    sm.logMonoTime.update(dict.fromkeys(sm, now))
    sm["selfdriveState"].personality = level
    turning = radius is not None and t < turn_s
    curvature = 1.0 / radius if turning else 0.0
    sm["controlsState"].curvature = curvature
    sm["modelV2"].action.desiredCurvature = curvature
    cs = sm["carState"]
    cs.vEgo, cs.aEgo, cs.standstill = v, pipe[-1], v < 0.01
    sm["modelV2"].action.desiredAcceleration = model_accel
    d = None
    if lead is not None:
      d, vl = lead(t)
      d -= x
      ld = sm["radarState"].leadOne
      ld.present = ld.radar = True
      ld.radarTrackId, ld.modelProb, ld.yRel = 1, 0.9, 0.0
      ld.dRel, ld.vLead, ld.vLeadK, ld.vRel, ld.aLeadTau = d, vl, vl, vl - v, 1.5
    if runtime is not None:
      runtime.select(level)
    planner.update(sm, launch=runtime, now_ns=now)
    a, stop = float(planner.output_a_target), bool(planner.output_should_stop)
    if stop:
      a = min(a, -0.5)
    rows.append((t, v, a, turning, d))  # the speed the planner saw
    pipe = [a] + pipe[:-1]
    v = max(0.0, v + pipe[-1] * DT_MDL)
    x += v * DT_MDL
  return rows


@pytest.mark.parametrize("level", LEVELS)
def test_planner_turn_limit_and_level_cap(level):
  rows = corner_drive(level)
  for _, v, a, turning, _ in rows:
    if turning:  # in the 15 m turn: within the lateral limit and the level cap
      assert a <= min(level_cap(level, v), sqrt(max(0.0, 4.0 - (v * v / 15.0) ** 2))) + 1e-6
  # the car does not speed up past what the turn leaves: lateral acceleration stays about 2 m/s^2 (0.2 s actuator lag)
  assert max(v * v / 15.0 for _, v, _, turning, _ in rows if turning) <= 2.1


@pytest.mark.parametrize("level", LEVELS)
def test_planner_after_the_turn_like_a_launch(level):
  rows = corner_drive(level)
  after = [(t, v, a) for t, v, a, turning, _ in rows if t >= 3.0 + STRAIGHT_S + DT_MDL]
  limited = [(t, v, a) for t, v, a in after if v < kph(40)]
  assert limited, "the drive reaches the straight below 40 km/h"
  for _, v, a in limited:
    assert a <= level_cap(level, v) + 1e-6


@pytest.mark.parametrize("level", (P.standard, P.relaxed, P.moreRelaxed))
def test_planner_rise_in_and_after_the_turn(level):
  rows = corner_drive(level)
  for (_, _, a0, _, _), (_, v1, a1, _, _) in zip(rows, rows[1:], strict=False):
    if v1 < kph(40) and a0 >= 0.0:
      assert a1 - a0 <= JERKS[level] * DT_MDL + 1e-6


@pytest.mark.parametrize("level", LEVELS)
def test_planner_lead_braking_in_the_turn_still_wins(level, monkeypatch):
  # a lead 20 m ahead at 15 km/h brakes to a stop at 1.5 m/s^2 in the turn: never closer than the planner without the limit
  def lead(t):
    v_lead = max(0.0, kph(15) - 1.5 * max(0.0, t - 1.0))
    t_stop = 1.0 + kph(15) / 1.5
    x = 20.0 + kph(15) * min(t, 1.0) + (kph(15) * (min(t, t_stop) - 1.0) - 0.75 * (min(t, t_stop) - 1.0) ** 2 if t > 1.0 else 0.0)
    return x, v_lead
  # kova_launchaccelpush3_1205 (janpoo 2026-12-05 19:40 'A'): in a turn the planner with the launch state takes the lead MPC
  # weight of before (personality_weights.TURN_MPC_JERK_FACTOR, janpoo 18:40 '2.B'), so the planner without it, compared
  # with, takes that weight too; the scene, the lead and the thresholds are as they were.
  # KOVA: 회전 안 MPC 무게가 지금 값이라 견주는 '성향 상태 없는 플래너'도 같은 무게로 돈다(장면·앞차·문턱 그대로).
  import openpilot.kovapilot.config.personality_weights as pw
  new = corner_drive(level, lead=lead)
  with monkeypatch.context() as m:
    m.setattr(pw, "MPC_JERK_FACTOR", dict(pw.TURN_MPC_JERK_FACTOR))
    base = corner_drive(level, launch=False, lead=lead)
  assert min(d for *_, d in new) >= min(d for *_, d in base) - 1e-6
  assert min(d for *_, d in new) > 2.0


@pytest.mark.parametrize("level", LEVELS)
def test_planner_straight_driving_is_untouched(level):
  assert corner_drive(level, radius=None) == corner_drive(level, radius=None, launch=False)


def test_curve_cap_under_3_mps_is_released_at_the_cruise_jerk():
  cp = car.CarParams.new_message(openpilotLongitudinalControl=True, pcmCruise=False, longitudinalActuatorDelay=0.2)
  planner = LongitudinalPlanner(cp, init_v=4.0)
  sm = make_inputs(4.0)
  sm["modelV2"].action.desiredAcceleration = 2.0
  i = 0
  for i in range(40):  # the curve asks for 3.2 m/s while the car drives 4 m/s: the cap slows the car
    sm.logMonoTime.update(dict.fromkeys(sm, 1_000_000_000 + i * DT_NS))
    planner.update(sm, curve_speed_cap=3.2, curve_eligible=True, now_ns=1_000_000_000 + i * DT_NS)
  cap_before = planner.a_speed_cap
  assert cap_before is not None and cap_before < 0.0
  # under 3 m/s the curve stops counting: the cap is released at the cruise jerk limit, not dropped at once
  sm["carState"].vEgo = 2.9
  step = float(np.interp(2.9, J_CRUISE_BP, J_CRUISE_VALS)) * DT_MDL
  outs = []
  for k in range(1, 60):
    sm.logMonoTime.update(dict.fromkeys(sm, 1_000_000_000 + (i + k) * DT_NS))
    planner.update(sm, curve_speed_cap=None, curve_eligible=False, now_ns=1_000_000_000 + (i + k) * DT_NS)
    if cap_before + k * step < planner.a_cruise:  # still below the cruise: the cap rises one jerk step per frame
      assert planner.a_speed_cap == pytest.approx(cap_before + k * step)
    outs.append(float(planner.output_a_target))
  for k, a in enumerate(outs, start=1):
    assert a <= cap_before + k * step + 1e-6
  assert planner.a_speed_cap is None and not planner.speed_cap_releasing  # released in the end
  assert max(outs) > cap_before + 10 * step  # it did rise


def test_other_speed_caps_still_end_at_once():
  # a camera, road limit, bump or lane change cap whose input stops counting ends at once as before
  cp = car.CarParams.new_message(openpilotLongitudinalControl=True, pcmCruise=False, longitudinalActuatorDelay=0.2)
  planner = LongitudinalPlanner(cp, init_v=25.0)
  sm = make_inputs(25.0)
  for i in range(10):
    sm.logMonoTime.update(dict.fromkeys(sm, 1_000_000_000 + i * DT_NS))
    planner.update(sm, camera_speed_cap=15.0, camera_eligible=True, curve_speed_cap=20.0, curve_eligible=True)
  assert planner.speed_cap_source == "camera"
  planner.update(sm, camera_speed_cap=15.0, camera_eligible=False, curve_speed_cap=None, curve_eligible=True)
  assert planner.a_speed_cap is None and planner.speed_cap_source is None
