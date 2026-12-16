"""KOVA kova_stopaeb2_1206 (janpoo 2026-12-05 23:49:19 '그래 그렇게 하자', thread 정지차 인식·앞차 감속 안 함): A and E1.

A (radard): the stock camera SCC point (opendbc hyundai radar_interface SCC_TRACK_ID) leads only while it stands or is slow
(|vLead| < 4 m/s) and a model lead (leadsV3 0, 2, 4 s) with prob >= 0.3 is within max(25 %, 10 m) of it, 0.25 s in a row,
with the SCC distance and speed, in place of a vision-only lead or of no lead. A lead matched to a radar track stays; the
model match, the cut-in, the low speed lead and leadTwo never see the SCC point, a moving one included.
E1 (planner): with that lead, stopping 2 m before it needing 2.5 m/s^2 or more raises the forward collision warning and puts
ACCEL_MIN in the candidates (longitudinal only); under 2.0 for 0.5 s, no A lead or standing ends it. controlsd sets
carControl.kovaStoppedLeadBrake only with longActive. The side lane checks and the app objects leave the SCC point out.
7df scene (2026-12-05 20:23:35.65): 62 km/h, standing car 77.5 m (SCC -17.5 m/s), model prob 0.46 at about 62 m and 50 km/h.

kova_sccport_1206 (janpoo 2026-12-06 13:29:52 '1. C'): A gave way to C (kovapilot/longitudinal/stopped_scc_lead.py SccLead: carrot's
SCC fill and leadTwo plus KOVA's closing and hold; the camera lead is leadsV3[0] only). The tests here hold for C as they are. Not
here, they fixed what only A did (the 2 s model lead, no speed check): test_standing_scc_object_the_model_sees_leads_after_the_hold,
test_only_standing_or_slow, test_one_frame_without_confirmation_restarts_the_hold. C itself: test_scc_lead_c_1206.py.

KOVA: 정지차 A(서 있거나 느린 순정 SCC 물체 + 카메라 확인 → 앞차)·E1(급하면 경고 + -3.5, 종방향 켜짐에서만, 그때만 저크 10) 시험."""
from types import SimpleNamespace
from unittest.mock import MagicMock

import numpy as np
import pytest
from opendbc.car.hyundai.radar_interface import SCC_TRACK_ID
from opendbc.car.interfaces import ACCEL_MIN
from opendbc.car.structs import car

from openpilot.kovapilot.tests.model_leads import no_model_leads  # kova_up10_1215 4부: comma 1.0 leadsV3 (model sees no lead)
from openpilot.cereal import custom, log, messaging
from openpilot.common.realtime import DT_MDL
from openpilot.kovapilot.gateway import radar_objects as ro
from openpilot.kovapilot.lateral import auto_lane_change as alc
from openpilot.kovapilot.longitudinal import stopped_scc_lead as ssl
from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner
from openpilot.selfdrive.controls.radard import RadarD

KPH = 1 / 3.6
XS = np.linspace(0.0, 150.0, 33)
HOLD = round(ssl.SCC_LEAD_HOLD / DT_MDL)


class FakeSM:
  def __init__(self):
    self.d = {}
    self.seen = {"modelV2": True}
    self.recv_frame = {"carState": 0}
    self.logMonoTime = {"modelV2": 0}

  def __getitem__(self, k):
    return self.d[k]

  def all_checks(self):
    return True


def radar_data(points):
  msg = messaging.new_message("radarTracks")
  rt = msg.radarTracks
  rt.init("points", len(points))
  for p, (i, d, y, v) in zip(rt.points, points, strict=True):
    p.trackId, p.dRel, p.yRel, p.vRel = i, d, y, v
  return msg.as_reader().radarTracks


def model_msg(leads, v_ego):
  """leads: (prob, x from the camera, v over the ground) for leadsV3 0, 2, 4 s."""
  msg = messaging.new_message("modelV2")
  md = msg.modelV2
  md.position.x = [float(x) for x in XS]
  md.position.y = [0.0] * len(XS)
  md.velocity.x = [float(v_ego)] * len(XS)
  md.init("laneLines", 4)
  for line, o in zip(md.laneLines, (-5.25, -1.75, 1.75, 5.25), strict=True):
    line.x = [float(x) for x in XS]
    line.y = [o] * len(XS)
  md.laneLineProbs = [0.5, 0.9, 0.9, 0.5]
  md.init("leadsV3", 3)
  for lead, (prob, x, v) in zip(md.leadsV3, leads, strict=True):
    lead.prob = prob
    lead.x, lead.y, lead.v, lead.a = [x], [0.0], [v], [0.0]
    lead.xStd, lead.yStd, lead.vStd = [1.0], [1.0], [1.0]
  return msg.as_reader().modelV2


def run_radard(frames, v_ego, warm=3):
  """frames: [(radar points [(id, dRel, yRel, vRel)], model leads)] -> leadOne per frame (dicts); first `warm` frames with no
  radar point and no model lead (the speed history for radarDelay fills, as when driving before the object shows up)"""
  rd = RadarD(0.1)
  sm = FakeSM()
  cs = messaging.new_message("carState")
  cs.carState.vEgo = v_ego
  sm.d["carState"] = cs.as_reader().carState
  out = []
  warm_frames = [([], ((0.0, 100.0, v_ego),) * 3)] * warm
  for k, (points, leads) in enumerate(warm_frames + list(frames)):
    sm.d["modelV2"] = model_msg(leads, v_ego)
    sm.logMonoTime["modelV2"] = int(k * DT_MDL * 1e9)
    sm.recv_frame["carState"] += 1
    rd.update(sm, radar_data(points))
    if k >= warm:
      out.append(rd.radar_state.leadOne.to_dict())
  return out


def scene_7df(n=20, prob=0.46, scc_v=None, extra=(), model_ratio=62.0 / 77.5, model_fixed=None, model_v=50 * KPH, v_ego=62 * KPH):
  """62 km/h towards a standing car first at 77.5 m; the model lead (2 s) at 0.8 of its distance (62 m at 77.5 m) and 50 km/h."""
  frames = []
  for k in range(n):
    d = 77.5 - v_ego * DT_MDL * k
    v_rel = -v_ego if scc_v is None else scc_v - v_ego
    points = [(SCC_TRACK_ID, d, 0.0, v_rel), *extra]
    x = (model_ratio * d if model_fixed is None else model_fixed) + 1.52
    frames.append((points, ((0.2, x, model_v), (prob, x, model_v), (0.1, 90.0, model_v))))
  return frames


def without_scc_point(frames):
  return [([p for p in points if p[0] != SCC_TRACK_ID], leads) for points, leads in frames]


# ---- A (radard)

@pytest.mark.parametrize("prob", [0.29, 0.1, 0.0])
def test_no_lead_when_the_model_does_not_see_it(prob):
  frames = scene_7df(prob=prob)
  assert run_radard(frames, 62 * KPH) == run_radard(without_scc_point(frames), 62 * KPH)


def test_model_lead_elsewhere_is_no_confirmation():
  # 30 m vs 77.5 m: more than max(25 %, 10 m)
  frames = scene_7df(prob=0.9, model_fixed=30.0)
  assert run_radard(frames, 62 * KPH) == run_radard(without_scc_point(frames), 62 * KPH)


def test_moving_scc_point_never_used_with_a_vision_lead():
  # a car 40 m ahead at 50 km/h, the model sees it (prob 0.9), the SCC point the same car: as before (vision lead)
  v = 62 * KPH
  frames = [([(SCC_TRACK_ID, 40.0, 0.0, 50 * KPH - v)], ((0.9, 41.5, 50 * KPH), (0.9, 41.5, 50 * KPH), (0.2, 80.0, 50 * KPH)))
            for _ in range(30)]
  out = run_radard(frames, v)
  assert out == run_radard(without_scc_point(frames), v)
  assert out[-1]["present"] and not out[-1]["radar"]


def test_radar_matched_lead_stays():
  # group 3 also reports the standing car and the model has it right (prob 0.9, standing): the group 3 track leads as before
  v = 62 * KPH
  frames = [([(SCC_TRACK_ID, 60.0, 0.0, -v), (3, 60.2, 0.1, -v)], ((0.9, 61.6, 0.0), (0.9, 61.6, 0.0), (0.5, 61.6, 0.0)))
            for _ in range(30)]
  out = run_radard(frames, v)
  assert out == run_radard(without_scc_point(frames), v)
  assert out[-1]["radarTrackId"] == 3


def test_a_vision_only_lead_is_replaced():
  # the model sees the standing car at prob 0.6 but at 50 km/h (7df 20:23:36.71): before a vision lead at 50 km/h, now SCC
  frames = scene_7df(prob=0.6)
  frames = [(p, ((0.6, lead[1][1], lead[1][2]), lead[1], lead[2])) for p, lead in frames]
  base = run_radard(without_scc_point(frames), 62 * KPH)
  new = run_radard(frames, 62 * KPH)
  assert base[-1]["present"] and not base[-1]["radar"] and base[-1]["vLead"] > 10.0
  assert new[-1]["radarTrackId"] == SCC_TRACK_ID and abs(new[-1]["vLead"]) < 0.5
  assert new[:HOLD - 1] == base[:HOLD - 1]  # until the hold is over, as before


def test_scc_point_is_no_low_speed_or_cut_in_lead():
  # 7 km/h, a standing SCC object 10 m straight ahead the model does not see: before, a radar track there would lead (low speed);
  # the SCC point does not (it leads only through A)
  v = 2.0
  frames = [([(SCC_TRACK_ID, 10.0, 0.0, -v)], ((0.1, 11.5, 0.0), (0.1, 11.5, 0.0), (0.1, 11.5, 0.0))) for _ in range(20)]
  out = run_radard(frames, v)
  assert out == run_radard(without_scc_point(frames), v)
  assert not out[-1]["present"]
  # a side lane SCC point moving in is no cut-in either
  frames = [([(SCC_TRACK_ID, 20.0, 3.5 - 0.8 * DT_MDL * k, -2.0)], ((0.0, 60.0, 18.0),) * 3) for k in range(60)]
  assert run_radard(frames, 20.0) == run_radard(without_scc_point(frames), 20.0)


def test_without_scc_keeps_the_same_dict():
  tracks = {1: object(), 2: object()}
  assert ssl.without_scc(tracks) is tracks
  assert list(ssl.without_scc({**tracks, SCC_TRACK_ID: object()})) == [1, 2]


# ---- E1 (planner)

def test_stop_decel():
  assert ssl.stop_decel(62 * KPH, 0.0, 77.5) == pytest.approx((62 * KPH) ** 2 / (2 * 75.5))  # 1.96: E1 off in the 7df scene
  assert ssl.stop_decel(80 * KPH, 0.0, 77.0) == pytest.approx(3.29, abs=0.01)
  assert ssl.stop_decel(10.0, 12.0, 30.0) == 0.0
  assert ssl.stop_decel(5.0, 0.0, 2.0) == float("inf")


def a_lead(d, v_lead, track_id=SCC_TRACK_ID, prob=0.4):
  return log.RadarState.LeadData(dRel=d, vLead=v_lead, vLeadK=v_lead, vRel=0.0, present=True, radar=True, radarTrackId=track_id,
                                 modelProb=prob, aLeadTau=1.5)


def test_brake_hysteresis():
  b = ssl.StoppedLeadBrake()
  v = 20.0
  d_on = 2.0 + v ** 2 / (2 * 2.5)
  assert not b.update(a_lead(d_on + 0.5, 0.0), v, False)
  assert b.update(a_lead(d_on, 0.0), v, False)
  # 2.2 keeps it on
  for _ in range(30):
    assert b.update(a_lead(2.0 + v ** 2 / (2 * 2.2), 0.0), v, False)
  # under 2.0: off after 0.5 s; one frame at 2.0 starts that time again
  d_off = 2.0 + v ** 2 / (2 * 1.9)
  for _ in range(9):
    assert b.update(a_lead(d_off, 0.0), v, False)
  assert b.update(a_lead(2.0 + v ** 2 / (2 * 2.05), 0.0), v, False)
  for _ in range(9):
    assert b.update(a_lead(d_off, 0.0), v, False)
  assert not b.update(a_lead(d_off, 0.0), v, False)
  # no A lead (a group 3 lead, a vision lead, no lead) or standing: off at once and never on
  for lead in (a_lead(10.0, 0.0, track_id=3), log.RadarState.LeadData(dRel=10.0, vLead=0.0, present=True, radar=False),
               log.RadarState.LeadData()):
    b = ssl.StoppedLeadBrake()
    assert not b.update(lead, v, False)
  b = ssl.StoppedLeadBrake()
  assert b.update(a_lead(10.0, 0.0), v, False)
  assert not b.update(a_lead(10.0, 0.0), v, True)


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
  model = sm["modelV2"]
  model.action.desiredAcceleration = 2.0
  return sm


class Inputs(dict):
  def all_checks(self, services=None):
    return True


def plan(lead, v_ego, engaged=True, frames=3):
  cp = car.CarParams.new_message(openpilotLongitudinalControl=True, pcmCruise=False, longitudinalActuatorDelay=0.5)
  planner = LongitudinalPlanner(cp, init_v=v_ego)
  sm = Inputs(planner_sm(lead, v_ego, engaged))
  sm.logMonoTime = dict.fromkeys(sm, 0)
  sm.valid = dict.fromkeys(sm, True)
  sm.alive = dict.fromkeys(sm, True)
  out = []
  for _ in range(frames):
    planner.update(sm)
    pm = MagicMock()
    planner.publish(sm, pm)
    msg = pm.send.call_args.args[1].longitudinalPlan
    # kova_up10_1215 5부 B: the flag is kovaLongitudinalPlan's, sent just before
    kova = next(c.args[1] for c in pm.send.call_args_list if c.args[0] == "kovaLongitudinalPlan").kovaLongitudinalPlan
    out.append((float(planner.output_a_target), bool(planner.fcw), bool(kova.kovaStoppedLeadBrake), bool(msg.fcw)))
  return out


def test_e1_warns_and_brakes_at_the_limit():
  # 80 km/h, standing A lead 60 m ahead: 4.3 m/s^2 needed
  out = plan(a_lead(60.0, 0.0), 80 * KPH)
  for a, fcw, flag, msg_fcw in out:
    assert a == pytest.approx(ACCEL_MIN)
    assert fcw and flag and msg_fcw


def test_e1_not_for_a_group3_lead_or_needing_less():
  # the same car as a group 3 lead (prob 0.4: no MPC warning either): no E1
  for _, fcw, flag, _ in plan(a_lead(60.0, 0.0, track_id=3), 80 * KPH):
    assert not fcw and not flag
  # the 7df scene: 62 km/h, 77.5 m (1.96 m/s^2): A lead, no E1, the plan as with the same lead from group 3
  assert plan(a_lead(77.5, 0.0), 62 * KPH, frames=10) == plan(a_lead(77.5, 0.0, track_id=3), 62 * KPH, frames=10)
  assert not any(fcw or flag for _, fcw, flag, _ in plan(a_lead(77.5, 0.0), 62 * KPH, frames=10))


def test_e1_not_engaged_warns_without_braking():
  # not engaged: the warning as the MPC one (selfdrived shows it only engaged), no ACCEL_MIN candidate, no flag
  for _, fcw, flag, msg_fcw in plan(a_lead(60.0, 0.0), 80 * KPH, engaged=False):
    assert fcw and msg_fcw and not flag


# ---- controlsd

def controls_cc(plan_flag, override=False, enabled=True):
  from openpilot.selfdrive.controls import controlsd
  c = object.__new__(controlsd.Controls)
  c.CP = car.CarParams.new_message(steerControlType="angle", openpilotLongitudinalControl=True)
  lp = SimpleNamespace(stiffnessFactor=1.0, steerRatio=14.0, angleOffsetDeg=0.0, roll=0.0)
  model = no_model_leads(log.ModelDataV2.new_message())
  ss = log.SelfdriveState.new_message(enabled=enabled, active=enabled)
  CS = car.CarState.new_message(gearShifter="drive", vEgo=20.0, vCruise=80.0)
  events = [SimpleNamespace(overrideLongitudinal=True)] if override else []
  sm = {"carState": CS, "vehicleParameters": lp, "modelV2": model, "selfdriveState": ss, "onroadEvents": events,
        # kova_up10_1215 5부 B: our fields of selfdriveState, modelV2 and longitudinalPlan in their kova messages
        "kovaSelfdriveState": custom.KovaSelfdriveState.new_message(), "kovaModelMeta": custom.KovaModelMeta.new_message(),
        "kovaLongitudinalPlan": SimpleNamespace(kovaStoppedLeadBrake=plan_flag),
        "longitudinalPlan": SimpleNamespace(aTarget=-3.5, shouldStop=False),
        "lateralDelay": SimpleNamespace(lateralDelay=0.1), "lateralManeuverPlan": None}
  c.sm = MagicMock()
  c.sm.__getitem__.side_effect = sm.__getitem__
  c.sm.valid = {"lateralManeuverPlan": False}
  c.sm.alive = {"modelV2": True}
  c.VM = MagicMock()
  c.VM.calc_curvature.return_value = 0.0
  c.LaC = MagicMock()
  c.LaC.update.return_value = (0.0, 0.0, None)
  c.LoC = MagicMock()
  c.LoC.update.return_value = -3.5
  c.LoC.long_control_state = "pid"
  c.CI = MagicMock()
  c.CI.get_pid_accel_limits.return_value = (-3.5, 2.0)
  c.curvature = c.desired_curvature = 0.0
  c.steer_limited_by_safety = False
  CC, _ = c.state_control()
  return CC


def test_controlsd_flag_only_with_longitudinal_active():
  assert controls_cc(True).kovaStoppedLeadBrake
  assert not controls_cc(False).kovaStoppedLeadBrake
  assert not controls_cc(True, override=True).kovaStoppedLeadBrake  # accelerator
  assert not controls_cc(True, enabled=False).kovaStoppedLeadBrake  # brake / off


# ---- the SCC point outside the side lane checks and the app objects

def test_side_lane_checks_leave_the_scc_point_out():
  v = 20.0
  model = model_msg(((0.0, 60.0, 18.0),) * 3, v)
  # an SCC point placed where a left lane object would be (yRel 3.5): not a side lane object; a group 3 point there is
  pts = radar_data([(SCC_TRACK_ID, 15.0, 3.5, -2.0), (5, 15.0, 3.5, -2.0)]).points
  assert [o[0] for o in alc.side_radar_objects(pts, model, 0)] == [5]
  sm = {"radarTracks": radar_data([(SCC_TRACK_ID, 15.0, 3.5, -2.0), (5, 15.0, 3.5, -2.0)])}
  assert [p.trackId for p in alc.radar_points(sm)] == [5]
  only_group3 = radar_data([(5, 15.0, 3.5, -2.0)])
  assert [p.trackId for p in alc.radar_points({"radarTracks": only_group3})] == [5]


def test_app_objects_leave_the_scc_point_out():
  assert ro.radar_points is alc.radar_points
