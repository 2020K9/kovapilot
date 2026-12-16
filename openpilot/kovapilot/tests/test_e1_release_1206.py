"""KOVA kova_e1side_1206 (janpoo 2026-12-06 15:06:03 '5. B', thread 정지차 인식·앞차 감속 안 함): E1 released over 0.2 s, and E1
at its threshold BRAKE_ON_DECEL.

E1 (kovapilot/longitudinal/stopped_scc_lead.py StoppedLeadBrake) starts once stopping 2 m before the SCC leadOne needs
BRAKE_ON_DECEL m/s^2: the threshold tests read that constant (0.5 and 0.05 under it off, 0.05 over it on) and only test_constants
pins its value; the rest as before (-3.5, leadOne only, also under 10 km/h, off under 2.0 for 0.5 s / no SCC lead / standing).
When it ends, the warning and the flag (longitudinalPlan.kovaStoppedLeadBrake @41) go in that frame, and from that frame (t = 0)
for 0.2 s (4 planner frames) the plan (aTarget) is min(ordinary, at_end + t / 0.2 s x (ordinary - at_end)) — at_end the plan of
the last E1 frame, ordinary the lowest other candidate (BrakeRelease) — then the ordinary plan: never above the ordinary plan,
E1 again at once, on to the end without a lead.
KOVA: E1 문턱 = 상수 BRAKE_ON_DECEL(-0.5·-0.05 안 켬·+0.05 켬, 시속 72·62·9 km, 값은 test_constants 한 줄)·풀릴 때 0.2초(0·0.05·0.10·
0.15·0.20·0.25초 값)·보통 계획이 더 세면 그 값·풀리는 사이 다시 켜짐·앞차 없어짐·시속 10 km 밑 시험."""
from types import SimpleNamespace
from unittest.mock import MagicMock

import numpy as np
import pytest
from opendbc.car.hyundai.radar_interface import SCC_TRACK_ID
from opendbc.car.interfaces import ACCEL_MAX, ACCEL_MIN
from opendbc.car.structs import car

from openpilot.kovapilot.tests.model_leads import no_model_leads  # kova_up10_1215 4부: comma 1.0 leadsV3 (model sees no lead)
from openpilot.cereal import log
from openpilot.kovapilot.longitudinal import stopped_scc_lead as ssl
from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner

KPH = 1 / 3.6
NO_LEAD = log.RadarState.LeadData()


def scc_lead(d, v_lead=0.0, track_id=SCC_TRACK_ID):
  return log.RadarState.LeadData(dRel=d, vLead=v_lead, vLeadK=v_lead, vRel=0.0, present=True, radar=True, radarTrackId=track_id,
                                 modelProb=0.5, aLeadTau=1.5)


def need_d(v, need):
  """the distance at which stopping 2 m before a standing lead needs `need` m/s^2 at v"""
  return 2.0 + v ** 2 / (2 * need)


# ---- the threshold

def test_constants():
  assert ssl.BRAKE_ON_DECEL == 2.5 and ssl.BRAKE_OFF_DECEL == 2.0 and ssl.BRAKE_OFF_TIME == 0.5
  assert ssl.BRAKE_RELEASE_TIME == 0.2 and ssl.BrakeRelease().frames == 4  # 0.2 s at the planner's 20 Hz


@pytest.mark.parametrize("v", [20.0, 62 * KPH, 9 * KPH])
@pytest.mark.parametrize("off,on", [(-0.5, False), (-0.05, False), (0.05, True)])
def test_e1_starts_at_the_threshold(v, off, on):
  need = ssl.BRAKE_ON_DECEL + off
  b = ssl.StoppedLeadBrake()
  assert b.update(scc_lead(need_d(v, need)), v, False) == on
  assert b.decel == pytest.approx(need)


def test_e1_keeps_its_release_rule():
  # on at 3.05; 2.05 keeps it (off under 2.0 for 0.5 s as before)
  v = 20.0
  b = ssl.StoppedLeadBrake()
  assert b.update(scc_lead(need_d(v, 3.05)), v, False)
  for _ in range(30):
    assert b.update(scc_lead(need_d(v, 2.05)), v, False)
  for _ in range(9):
    assert b.update(scc_lead(need_d(v, 1.9)), v, False)
  assert not b.update(scc_lead(need_d(v, 1.9)), v, False)


# ---- BrakeRelease alone

def release_run(ordinary, at_end=ACCEL_MIN, braking=None, planned=None):
  """one E1 frame, then frames with E1 off (or as `braking`): per frame the plan min(ordinary, candidate) and the candidate"""
  r = ssl.BrakeRelease()
  assert r.update(True, 0.0, ACCEL_MIN, True) is None
  out = []
  a_prev = at_end
  for k, a_ord in enumerate(ordinary):
    brk = braking[k] if braking is not None else False
    pl = planned[k] if planned is not None else True
    cand = r.update(brk, a_prev, a_ord, pl)
    a = ACCEL_MIN if brk else (a_ord if cand is None else min(a_ord, cand))
    out.append((a, cand))
    a_prev = a
  return out


def test_release_over_0_2_s():
  # from -3.5 to an ordinary plan of -2.5: t = 0, 0.05, 0.10, 0.15, 0.20, 0.25 s
  out = release_run([-2.5] * 6)
  assert [a for a, _ in out] == pytest.approx([-3.5, -3.25, -3.0, -2.75, -2.5, -2.5])
  assert [c is None for _, c in out] == [False] * 4 + [True] * 2
  # to a positive ordinary plan (no lead any more): the same straight line
  assert [a for a, _ in release_run([0.5] * 6)] == pytest.approx([-3.5, -2.5, -1.5, -0.5, 0.5, 0.5])


def test_release_takes_a_stronger_ordinary_plan():
  # E1 ended at -3.0 and the ordinary plan brakes harder (-3.2): that value all along (never less braking)
  out = release_run([-3.2] * 6, at_end=-3.0)
  assert [a for a, _ in out] == pytest.approx([-3.2] * 6)
  # an ordinary plan at the limit all along stays there
  assert [a for a, _ in release_run([ACCEL_MIN] * 6)] == pytest.approx([ACCEL_MIN] * 6)
  # the ordinary plan braking harder at 0.10 s: the line goes from -3.5 towards it (-3.35), never above it
  ordinary = [-2.5, -2.5, -3.2, -2.5, -2.5, -2.5]
  out = release_run(ordinary)
  assert [a for a, _ in out] == pytest.approx([-3.5, -3.25, -3.35, -2.75, -2.5, -2.5])
  assert all(a <= o + 1e-12 for (a, _), o in zip(out, ordinary, strict=True))


def test_release_ends_at_once_when_e1_is_back_and_starts_again_after():
  # E1 again at 0.10 s: -3.5 at once (no candidate); released again, a new 0.2 s from -3.5
  out = release_run([-2.5] * 9, braking=[False, False, True, False, False, False, False, False, False])
  assert [a for a, _ in out] == pytest.approx([-3.5, -3.25, ACCEL_MIN, -3.5, -3.25, -3.0, -2.75, -2.5, -2.5])


def test_release_without_planning():
  # the planner reset (no openpilot longitudinal, not engaged) in the frame E1 ends: no candidate
  out = release_run([-2.5] * 3, planned=[False, True, True])
  assert [c for _, c in out] == [None] * 3


# ---- the planner

def planner_sm(lead, v_ego, engaged=True):
  sm = {
    "carState": car.CarState.new_message(vEgo=v_ego, aEgo=0.0, vCruise=100.0, standstill=False),
    "carControl": car.CarControl.new_message(enabled=engaged, longActive=engaged),
    "controlsState": log.ControlsState.new_message(longControlState="pid" if engaged else "off"),
    "selfdriveState": log.SelfdriveState.new_message(enabled=engaged, active=engaged),
    "radarState": log.RadarState.new_message(leadOne=lead),
    "modelV2": no_model_leads(log.ModelDataV2.new_message()),
    "vehicleParameters": SimpleNamespace(roll=0.0),
  }
  sm["carState"].cruiseState.enabled = engaged
  sm["modelV2"].action.desiredAcceleration = 2.0
  return sm


class Inputs(dict):
  def all_checks(self, services=None):
    return True


class ReleaseSpy:
  """records the lowest other candidate the planner hands to BrakeRelease"""

  def __init__(self, inner):
    self.inner = inner
    self.calls = []

  def update(self, braking, a_prev, a_ordinary, planned):
    out = self.inner.update(braking, a_prev, a_ordinary, planned)
    self.calls.append((braking, a_prev, a_ordinary, planned, out))
    return out


def run_planner(leads, v_ego, engaged=True):
  """leads: leadOne per frame (v_ego kept, an open loop). Per frame: the published aTarget, shouldStop, flag @41 and fcw, E1 on,
  and the lowest other candidate."""
  cp = car.CarParams.new_message(openpilotLongitudinalControl=True, pcmCruise=False, longitudinalActuatorDelay=0.5)
  planner = LongitudinalPlanner(cp, init_v=v_ego)
  planner.stopped_lead_release = ReleaseSpy(planner.stopped_lead_release)
  sm = Inputs(planner_sm(leads[0], v_ego, engaged))
  sm.logMonoTime = dict.fromkeys(sm, 0)
  sm.valid = dict.fromkeys(sm, True)
  sm.alive = dict.fromkeys(sm, True)
  out = []
  for lead in leads:
    sm["radarState"] = log.RadarState.new_message(leadOne=lead)
    planner.update(sm)
    pm = MagicMock()
    planner.publish(sm, pm)
    msg = pm.send.call_args.args[1].longitudinalPlan
    # kova_up10_1215 5부 B: the flag is kovaLongitudinalPlan's, sent just before
    kova = next(c.args[1] for c in pm.send.call_args_list if c.args[0] == "kovaLongitudinalPlan").kovaLongitudinalPlan
    out.append(SimpleNamespace(a=msg.aTarget, stop=msg.shouldStop, flag=kova.kovaStoppedLeadBrake, fcw=msg.fcw,
                               e1=planner.stopped_lead_brake.active, ordinary=planner.stopped_lead_release.calls[-1][2]))
  return out


def expected_release(out, first):
  """the plan the formula gives from frame `first` (t = 0) on: 4 frames of the line, then the ordinary plan"""
  at_end = out[first - 1].a
  exp = []
  for k, o in enumerate(out[first:]):
    a = o.ordinary if k >= 4 else min(o.ordinary, at_end + k / 4 * (o.ordinary - at_end))
    exp.append(float(np.clip(a, ACCEL_MIN, ACCEL_MAX)))
  return exp


@pytest.mark.parametrize("v", [20.0, 62 * KPH, 9 * KPH])
def test_planner_threshold(v):
  # an SCC leadOne needing 0.05 under the threshold: no E1 (no -3.5, no flag); 0.05 over it: E1
  assert not any(o.e1 or o.flag for o in run_planner([scc_lead(need_d(v, ssl.BRAKE_ON_DECEL - 0.05))] * 3, v))
  out = run_planner([scc_lead(need_d(v, ssl.BRAKE_ON_DECEL + 0.05))] * 3, v)
  assert all(o.e1 and o.flag and o.fcw and o.a == pytest.approx(ACCEL_MIN) for o in out)


@pytest.mark.parametrize("v", [62 * KPH, 9 * KPH])
def test_planner_release_when_the_lead_goes(v):
  # E1 3 frames, then no lead at all: the flag and the warning go in that frame, the plan follows the 0.2 s line to the end
  out = run_planner([scc_lead(need_d(v, 3.5))] * 3 + [NO_LEAD] * 8, v)
  assert all(o.flag and o.a == pytest.approx(ACCEL_MIN) for o in out[:3])
  assert not any(o.flag or o.fcw or o.e1 for o in out[3:])
  assert [o.a for o in out[3:]] == pytest.approx(expected_release(out, 3), abs=1e-6)
  assert out[3].a == pytest.approx(ACCEL_MIN)  # t = 0: the plan of the last E1 frame
  assert out[4].a > out[3].a and out[7].a == pytest.approx(out[7].ordinary, abs=1e-6)  # 0.20 s: the ordinary plan
  assert not any(o.stop for o in out[3:]) or v < 3.0  # the release candidate never asks to stop


@pytest.mark.parametrize("gone", [False, True])
def test_planner_release_with_the_lead_kept(gone):
  # 72 km/h, E1 (3.5 needed), then the SCC lead farther (1.5 needed): off on the 10th such frame (0.5 s), then the line;
  # gone: no lead from 0.10 s of the release on — the line goes on to the end
  v = 20.0
  far = scc_lead(need_d(v, 1.5))
  out = run_planner([scc_lead(need_d(v, 3.5))] * 2 + [far] * 11 + [NO_LEAD if gone else far] * 7, v)
  first = next(i for i, o in enumerate(out) if not o.flag)
  assert first == 2 + 9
  assert not any(o.flag or o.e1 for o in out[first:])
  assert [o.a for o in out[first:]] == pytest.approx(expected_release(out, first), abs=1e-6)


def test_planner_e1_again_during_the_release():
  # released at frame 3, the SCC lead back needing 3.5 at 0.10 s: -3.5 and the flag at once
  v = 62 * KPH
  e1 = scc_lead(need_d(v, 3.5))
  out = run_planner([e1] * 3 + [NO_LEAD] * 2 + [e1] * 3, v)
  assert not out[3].flag and not out[4].flag and out[4].a > ACCEL_MIN
  assert all(o.flag and o.a == pytest.approx(ACCEL_MIN) for o in out[5:])


def test_planner_release_not_engaged():
  # not engaged: E1 warns as the MPC warning does (no -3.5, no flag), so there is nothing to release
  v = 62 * KPH
  out = run_planner([scc_lead(need_d(v, 3.5))] * 3 + [NO_LEAD] * 5, v, engaged=False)
  assert not any(o.flag for o in out) and all(o.e1 for o in out[:3])
  assert all(o.a == pytest.approx(float(np.clip(o.ordinary, ACCEL_MIN, ACCEL_MAX)), abs=1e-6) for o in out)
