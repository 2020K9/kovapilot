"""KOVA kova_drive10_1216 (janpoo 12/16 21:35:54 '2. A'): the 'lead departed' alert only (LeadGoState.departed, kovaLeadDeparted)
also comes from its own evidence - the lead seen up to 30 m and 1.8 m aside leaving 3 m at 0.5 m/s or more, also over a new radar
track number at or beyond the last one (log 00000828 12/16: of 54 stops behind a lead, 10 where the lead left first and the car
did not go; one alert, at 18:56:12 - the lead left at 0.6-0.9 m/s, 1.0-1.9 m aside, renumbered 6340 -> 6781 -> 6787 at 19:19).
Following the lead off (LeadGoState.following) and the launch keep the former evidence (20 m, 1.0 m aside, 1.0 m/s, a new number
from the start): the target, the stop and the plan source are as before.
KOVA: '앞차 출발' 알림만 0.5 m/s·옆 1.8 m·30 m·이어 봄 — 따라 출발 판정·차 움직임은 옛 기준 그대로."""
import numpy as np
import pytest

import openpilot.kovapilot.tests.test_lead_go_1207 as base
from openpilot.common.realtime import DT_MDL
from openpilot.kovapilot.bridges import launch_runtime as lrt
from openpilot.kovapilot.bridges.launch_runtime import LaunchRuntime
from openpilot.kovapilot.config.personality_weights import LAUNCH_PROFILE
from openpilot.kovapilot.longitudinal import launch_profile as lp
from openpilot.kovapilot.longitudinal.launch_profile import LaunchProfile, LeadGoInputs, LeadGoState
from openpilot.kovapilot.longitudinal.lead_restart import (DEPARTURE_CONFIRM_NS, LEAD_GO_ALERT_DEPARTURE_MPS, LEAD_GO_ALERT_MAX_DISTANCE_M,
                                                           LEAD_GO_ALERT_MAX_LATERAL_M, LEAD_GO_ALERT_SAME_LEAD_M, LEAD_GO_DEPARTURE_M,
                                                           LEAD_GO_DEPARTURE_MPS, LeadDeparture, LeadObservation)
from openpilot.cereal import log

P = log.LongitudinalPersonality
STOP_ONLY = lambda t, v: (True, 0.02, 3.0)  # noqa: E731  the model says stop and its path 10 s ahead does not go (red light)
CONFIRM = DEPARTURE_CONFIRM_NS // base.DT_NS


def steady_lead(v_lead, *, y=0.0, track=3015):
  """Standing at STAND_D until T_DEP, then leaving at a steady v_lead (m/s)."""
  def lead(t):
    tau = max(0.0, t - base.T_DEP)
    return {"track": track, "x": base.STAND_D + v_lead * tau, "v": v_lead if t >= base.T_DEP else 0.0, "y": y}
  return lead


def first_frame(lead, mps, frames=400):
  """The frame the departure is confirmed (the radarState distance and speed are float32, as the departure evidence reads them)."""
  stand = float(np.float32(base.STAND_D))
  for i in range(frames):
    ld = lead(i * DT_MDL)
    if float(np.float32(ld["x"])) - stand >= LEAD_GO_DEPARTURE_M and float(np.float32(ld["v"])) >= mps:
      return i + CONFIRM
  return None


def motion(rows):
  return [(r["a"], r["stop"], r["src"]) for r in rows]


def states(rows):
  return [r["lg"] for r in rows]


def test_the_values():
  assert (LEAD_GO_ALERT_DEPARTURE_MPS, LEAD_GO_ALERT_MAX_DISTANCE_M, LEAD_GO_ALERT_MAX_LATERAL_M, LEAD_GO_ALERT_SAME_LEAD_M) == (0.5, 30.0, 1.8, 0.5)
  assert (LEAD_GO_DEPARTURE_M, LEAD_GO_DEPARTURE_MPS) == (3.0, 1.0)  # following the lead off keeps its values


@pytest.mark.parametrize("v_lead", [0.6, 0.75, 0.9])
def test_a_slow_departure_alerts_without_moving_the_car(v_lead):
  lead = steady_lead(v_lead)
  rows = base.drive(lead=lead, model=STOP_ONLY)
  k = first_frame(lead, LEAD_GO_ALERT_DEPARTURE_MPS)
  assert first_frame(lead, LEAD_GO_DEPARTURE_MPS) is None  # the former evidence never had it
  assert base.first(rows, lambda r: r["lg"] == LeadGoState.departed) == k
  assert all(s == LeadGoState.departed for s in states(rows)[k:])
  assert motion(rows) == motion(base.drive(lead=lead, model=STOP_ONLY, old_call=True))
  assert all(r["stop"] for r in rows)


@pytest.mark.parametrize("y", [1.05, 1.3, 1.6])
def test_a_lead_1_0_to_1_6_m_aside_alerts(y):
  lead = lambda t: {**base.scene_lead(t), "y": y}  # noqa: E731
  rows = base.drive(lead=lead, model=STOP_ONLY)
  assert base.first(rows, lambda r: r["lg"] == LeadGoState.departed) == base.first_confirmed_frame()
  assert motion(rows) == motion(base.drive(lead=lead, model=STOP_ONLY, old_call=True))


def renumbered(t):
  """The 19:19 scene: standing 8.7 m ahead, leaving at 0.8 m/s while drifting aside, renumbered as it pulls away."""
  ld = steady_lead(0.8)(t)
  gone = ld["x"] - base.STAND_D
  ld["y"] = min(0.2 + 0.4 * gone, 1.7)
  ld["track"] = 6340 if gone < 1.8 else (6781 if gone < 5.0 else 6787)
  return ld


def test_a_renumbered_lead_keeps_its_evidence():
  rows = base.drive(lead=renumbered, model=STOP_ONLY)
  k = first_frame(renumbered, LEAD_GO_ALERT_DEPARTURE_MPS)
  assert base.first(rows, lambda r: r["lg"] == LeadGoState.departed) == k
  assert motion(rows) == motion(base.drive(lead=renumbered, model=STOP_ONLY, old_call=True))
  # a number at most LEAD_GO_ALERT_SAME_LEAD_M nearer goes on, more than that is another car: from the start
  dep = LeadDeparture(LEAD_GO_DEPARTURE_M, LEAD_GO_ALERT_DEPARTURE_MPS, follow_farther=True)
  ns = base.T0
  for i in range(11):
    dep.observe(LeadObservation(1, 10.0, 0.0, ns + i * base.DT_NS), True)
  assert dep.armed and dep.baseline_distance == 10.0
  dep.observe(LeadObservation(2, 9.6, 0.0, ns + 11 * base.DT_NS), True)
  assert dep.armed and dep.baseline_distance == 9.6  # the evidence went on (the stop time kept: still stable)
  dep.observe(LeadObservation(3, 9.0, 0.0, ns + 12 * base.DT_NS), True)
  assert dep.baseline_distance is None
  # the former use (follow_farther off) starts over at any new number, as before
  old = LeadDeparture(LEAD_GO_DEPARTURE_M, LEAD_GO_DEPARTURE_MPS)
  for i in range(11):
    old.observe(LeadObservation(1, 10.0, 0.0, ns + i * base.DT_NS), True)
  old.observe(LeadObservation(2, 10.5, 0.0, ns + 11 * base.DT_NS), True)
  assert old.baseline_distance is None


def test_a_nearer_car_coming_in_is_not_the_lead_leaving():
  def lead(t):
    ld = steady_lead(0.8)(t)
    if ld["x"] - base.STAND_D >= 2.0:  # a car cuts in 5 m ahead and stands
      return {"track": 4000, "x": 5.0, "v": 0.0, "y": 0.3}
    return ld
  rows = base.drive(lead=lead, model=STOP_ONLY)
  assert set(states(rows)) == {LeadGoState.none}


@pytest.mark.parametrize("y", [1.85, 2.6, 3.5])
def test_a_car_leaving_in_the_next_lane_does_not_alert(y):
  rows = base.drive(lead=steady_lead(1.2, y=y), model=STOP_ONLY)
  assert set(states(rows)) == {LeadGoState.none}


def test_a_lead_beyond_30_m_does_not_alert():
  far = lambda t: {**steady_lead(1.2)(t), "x": 31.0 + max(0.0, t - base.T_DEP) * 1.2}  # noqa: E731
  rows = base.drive(lead=far, model=STOP_ONLY)
  assert set(states(rows)) == {LeadGoState.none}


@pytest.mark.parametrize("scene", ["slow", "aside", "renumbered"])
def test_following_the_lead_off_keeps_the_former_evidence(scene):
  # the model path goes (scene_model): only the former evidence starts following; these leads never had it, so no departure
  lead = {"slow": steady_lead(0.8), "aside": lambda t: {**base.scene_lead(t), "y": 1.3}, "renumbered": renumbered}[scene]
  rows = base.drive(lead=lead)
  assert LeadGoState.following not in states(rows)
  assert motion(rows) == motion(base.drive(lead=lead, old_call=True))
  assert all(r["stop"] for r in rows)


@pytest.mark.parametrize("level", base.LEVELS)
def test_following_the_scene_lead_is_as_before(level):
  rows = base.drive(level)
  k = base.first_confirmed_frame()
  assert base.first(rows, lambda r: r["lg"] == LeadGoState.following) == k
  assert all(r["lg"] == LeadGoState.none for r in rows[:k])


def test_no_alert_while_driving():
  prof = LaunchProfile(LAUNCH_PROFILE[P.standard])
  lead_ns = base.T0
  for i in range(200):
    now = lead_ns + i * base.DT_NS
    seen = LeadObservation(3015, 10.0 + max(0, i - 40) * 0.05, 0.0 if i < 40 else 1.0, now)
    prof.constrain(None, allowed=True, standing=False, v_ego=6.0, should_stop=False, target_accel=0.3, previous_accel=0.3,
                   now_ns=now, dt=DT_MDL, lead_go=LeadGoInputs(0.3, True, 0.3, False, 3.0, seen))
    assert prof.lead_go_state == LeadGoState.none


def test_the_runtime_passes_the_alert_lead_further_and_wider():
  runtime = LaunchRuntime()
  seen = []
  real = LaunchProfile.constrain

  def spy(self, lead, **kw):
    seen.append((lead, kw.get("lead_go")))
    return real(self, lead, **kw)
  sm = base.Inputs(base.planner_inputs(vEgo=0.0, standstill=True, gearShifter="drive"))
  sm["carControl"].enabled = sm["carControl"].longActive = True
  sm["selfdriveState"].active = True
  sm.valid = dict.fromkeys(sm, True)
  sm.alive = dict.fromkeys(sm, True)
  sm.logMonoTime = dict.fromkeys(sm, base.T0)
  base.set_model(sm, True, 0.02, 3.0)
  with pytest.MonkeyPatch.context() as mp:
    mp.setattr(lrt.LaunchProfile, "constrain", spy)
    for d, y, launch_sees, alert_sees in ((12.0, 0.4, True, True), (25.0, 0.4, False, True), (12.0, 1.6, False, True),
                                          (31.0, 0.4, False, False), (12.0, 1.9, False, False)):
      base.set_lead(sm, {"track": 7, "x": d, "v": 0.0, "y": y}, 0.0, 0.0)
      runtime.constrain(sm, now_ns=base.T0, reset_state=False, should_stop=True, target_accel=0.02, previous_accel=0.0, dt=DT_MDL,
                        lead_go=LeadGoInputs(0.02, True, 0.6, False))
      lead, go = seen[-1]
      assert (lead is not None, go.alert_lead is not None) == (launch_sees, alert_sees), (d, y)
  assert lp.LEAD_GO_ALERT_DEPARTURE_MPS == LEAD_GO_ALERT_DEPARTURE_MPS
