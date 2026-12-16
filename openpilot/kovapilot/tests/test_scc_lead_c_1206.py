"""KOVA kova_sccport_1206 (janpoo 2026-12-06 13:29:52 '1. C / 2. A / 3. A', thread 정지차 인식·앞차 감속 안 함): C and E1.

radard's stock camera SCC point (opendbc hyundai radar_interface SCC_TRACK_ID) as a lead (kovapilot/longitudinal/stopped_scc_lead.py
SccLead), only without a lead matched to a radar track; the camera lead is the model's leadsV3[0]:
a  fill (carrot b32b2dc4 mode 2): the SCC point under 5 m/s that matches the camera lead — prob 0.40 (a matched one above 0.35 for
   10 frames), distance under max(5, 25 %, min(15, 2.5 xStd)) (2 m more once matched) and 15 m at most, speed under
   max(5, |v| (0.3..0.5)) (max(3x, 20) for an SCC point above 3 m/s), score 1e-4 for a new match — leadOne at once.
b  leadTwo (carrot mode 2): the SCC point under 5 m/s the camera lead supports (prob 0.40, speed 20 m/s, distance
   max(6, min(15, 30 %), min(15, 3 xStd))) 3 frames after the first (0.15 s), up to 2 frames (0.10 s) without support held once
   confirmed, more than 1 m nearer than leadOne and not leadOne itself.
c  closing (KOVA (나)): a standing SCC point (|vLead| < 4) a camera lead (prob 0.3, slower than vEgo - 3 m/s) is within max(25 %,
   10 m) of, 5 frames (0.25 s) in a row.
d  hold (KOVA (나')): after c while the SCC point continues (3 m from the frame before, |vLead| < 4); a radar-matched leadOne, a
   filled one (a) or no SCC point ends it.
E1 (planner, as in kova_stopaeb2_1206): on for an SCC leadOne (a, c, d) only, also under 10 km/h, never for an SCC leadTwo.
KOVA: 정지차 C(carrot 2번 채움·둘째 앞차 + KOVA 다가옴·쥠)·E1(첫째 앞차만, 시속 10 km 밑에서도) 시험."""
from types import SimpleNamespace
from unittest.mock import MagicMock

import numpy as np
import pytest
from opendbc.car.hyundai.radar_interface import SCC_TRACK_ID
from opendbc.car.interfaces import ACCEL_MIN
from opendbc.car.structs import car

from openpilot.kovapilot.tests.model_leads import no_model_leads  # kova_up10_1215 4부: comma 1.0 leadsV3 (model sees no lead)
from openpilot.cereal import log, messaging
from openpilot.common.realtime import DT_MDL
from openpilot.kovapilot.longitudinal import stopped_scc_lead as ssl
from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner
from openpilot.selfdrive.controls.radard import RadarD

KPH = 1 / 3.6
XS = np.linspace(0.0, 150.0, 33)
NOBODY = (0.0, 100.0, 0.0)  # a model lead at prob 0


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
  """leads: (prob, x from the camera, v over the ground[, xStd, vStd, y]) for leadsV3 0, 2, 4 s."""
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
  for lead, spec in zip(md.leadsV3, leads, strict=True):
    prob, x, v, x_std, v_std, y = tuple(spec) + (1.0, 1.0, 0.0)[len(spec) - 3:]
    lead.prob = prob
    lead.x, lead.y, lead.v, lead.a = [x], [y], [v], [0.0]
    lead.xStd, lead.yStd, lead.vStd = [x_std], [1.0], [v_std]
  return msg.as_reader().modelV2


def run_radard(frames, v_ego, warm=3):
  """frames: [(radar points [(id, dRel, yRel, vRel)], model leads)] -> (leadOne, leadTwo) dicts per frame, after `warm` frames with
  no radar point and no model lead (the speed history for radarDelay fills)"""
  rd = RadarD(0.1)
  sm = FakeSM()
  cs = messaging.new_message("carState")
  cs.carState.vEgo = v_ego
  sm.d["carState"] = cs.as_reader().carState
  out = []
  for k, (points, leads) in enumerate([([], (NOBODY,) * 3)] * warm + list(frames)):
    sm.d["modelV2"] = model_msg(leads, v_ego)
    sm.logMonoTime["modelV2"] = int(k * DT_MDL * 1e9)
    sm.recv_frame["carState"] += 1
    rd.update(sm, radar_data(points))
    if k >= warm:
      out.append((rd.radar_state.leadOne.to_dict(), rd.radar_state.leadTwo.to_dict()))
  return out


def cam(prob, d, v, x_std=1.0, v_std=1.0, y=0.0):
  """the camera lead (leadsV3[0]) at radar distance d"""
  return (prob, d + ssl.RADAR_TO_CAMERA, v, x_std, v_std, y)


def scene(n, d0, v_lead, camera, v_ego, moving=True, extra=lambda k, d: ()):
  """n frames with the SCC point first at d0 (vLead v_lead; nearer by (v_ego - v_lead) DT_MDL each frame when moving) and
  camera(k, d) -> leadsV3[0] (None: no SCC point that frame); leadsV3 2 s and 4 s see nothing."""
  frames = []
  d = d0
  for k in range(n):
    spec = camera(k, d)
    points = [(SCC_TRACK_ID, d, 0.0, v_lead - v_ego)] if spec is not None else []
    frames.append((points + list(extra(k, d)), (spec if spec is not None else NOBODY, NOBODY, NOBODY)))
    if moving:
      d -= (v_ego - v_lead) * DT_MDL
  return frames


def without_scc_point(frames):
  return [([p for p in points if p[0] != SCC_TRACK_ID], leads) for points, leads in frames]


def scc(out, which=0):
  """per frame: leadOne (which=0) or leadTwo (1) is the SCC point"""
  return [bool(o[which]["present"] and o[which]["radar"] and o[which]["radarTrackId"] == SCC_TRACK_ID) for o in out]


def lead_one(out):
  return [o[0] for o in out]


# ---- a: the fill (carrot 2), the SCC point slow but not standing (4.5 m/s) so c stays out

@pytest.mark.parametrize("prob,leads", [(0.39, False), (0.40, True), (0.6, True)])
def test_fill_camera_prob(prob, leads):
  frames = scene(10, 40.0, 4.5, lambda k, d: cam(prob, d, 4.5), 12.0)
  assert scc(run_radard(frames, 12.0)) == [leads] * 10  # at once, no hold time


@pytest.mark.parametrize("low,held", [(0.35, 0), (0.36, 10)])
def test_fill_matched_one_holds_above_035_for_10_frames(low, held):
  frames = scene(25, 40.0, 4.5, lambda k, d: cam(0.45 if k < 5 else low, d, 4.5), 12.0)
  got = scc(run_radard(frames, 12.0))
  assert got[:5 + held] == [True] * (5 + held)
  assert not any(got[5 + held:])  # the 11th low frame drops it, and it never comes back below 0.40


@pytest.mark.parametrize("err,leads", [(13.2, True), (13.5, False)])
def test_fill_distance_tolerance(err, leads):
  # the camera err farther: under max(5, 25 % of the camera distance (40 + err), min(15, 2.5 xStd 3))
  frames = scene(8, 40.0, 4.5, lambda k, d: cam(0.6, d + err, 4.5, x_std=3.0), 12.0, moving=False)
  assert scc(run_radard(frames, 12.0)) == [leads] * 8


def test_fill_distance_hysteresis_and_15m_cap():
  # matched at 13.2 m, then 14.9 m stays (tolerance + 2 m), 15.1 m drops (never more than 15 m)
  for err, held in ((14.9, True), (15.1, False)):
    frames = scene(10, 40.0, 4.5, lambda k, d, err=err: cam(0.6, d + (13.2 if k < 3 else err), 4.5, x_std=3.0), 12.0, moving=False)
    assert scc(run_radard(frames, 12.0)) == [True] * 3 + [held] * 7
  # far: 25 % of 85 m is over 15 m, the cap still holds a new match to 15 m
  for err, leads in ((14.9, True), (15.1, False)):
    frames = scene(5, 70.0, 4.5, lambda k, d, err=err: cam(0.6, d + err, 4.5, x_std=3.0), 12.0, moving=False)
    assert scc(run_radard(frames, 12.0)) == [leads] * 5


@pytest.mark.parametrize("cam_v,leads", [(6.9, True), (7.1, False)])
def test_fill_speed_tolerance(cam_v, leads):
  # SCC 2 m/s, the camera 4.9 / 5.1 m/s faster: max(5, 0.3 |v|) = 5 (vEgo 8: not closing in, c stays out)
  frames = scene(8, 30.0, 2.0, lambda k, d: cam(0.6, d, cam_v), 8.0, moving=False)
  assert scc(run_radard(frames, 8.0)) == [leads] * 8


@pytest.mark.parametrize("v_lead,leads", [(4.5, True), (2.9, False)])
def test_fill_moving_scc_point_speed_exception(v_lead, leads):
  # an SCC point above 3 m/s may be off by max(3 x 6, 20) = 20 m/s: the camera at 20 m/s
  frames = scene(8, 30.0, v_lead, lambda k, d: cam(0.6, d, 20.0, v_std=5.0), 15.0, moving=False)
  assert scc(run_radard(frames, 15.0)) == [leads] * 8


@pytest.mark.parametrize("v_lead,leads", [(4.9, True), (5.0, False)])
def test_fill_only_under_5_mps(v_lead, leads):
  frames = scene(8, 30.0, v_lead, lambda k, d: cam(0.6, d, v_lead), 15.0, moving=False)
  out = run_radard(frames, 15.0)
  assert scc(out) == [leads] * 8
  if not leads:
    assert out == run_radard(without_scc_point(frames), 15.0)  # nothing from the SCC point, leadTwo included


def test_fill_replaces_a_vision_only_lead_and_keeps_a_radar_one():
  v = 12.0
  frames = scene(8, 40.0, 4.5, lambda k, d: cam(0.7, d, 4.5), v)
  base = lead_one(run_radard(without_scc_point(frames), v))
  assert all(ld["present"] and not ld["radar"] for ld in base)
  assert scc(run_radard(frames, v)) == [True] * 8
  # a group 3 track there matched to the model lead stays leadOne
  frames = scene(8, 40.0, 4.5, lambda k, d: cam(0.7, d, 4.5), v, extra=lambda k, d: [(7, d + 0.3, 0.1, 4.5 - v)])
  out = run_radard(frames, v)
  assert [ld["radarTrackId"] for ld in lead_one(out)] == [7] * 8
  assert lead_one(out) == lead_one(run_radard(without_scc_point(frames), v))


# ---- b: leadTwo (carrot 2). vEgo 15, a standing SCC point, the camera 5 m farther at 12 m/s and 2 m to the side: a vision leadOne
# there (no fill: the speed does not match; no closing: not slower than vEgo - 3)

def b_camera(k, d, far=5.0):
  return cam(0.6, d + far, 12.0, y=2.0)


def test_lead_two_3_frames_after_the_first():
  frames = scene(12, 30.0, 0.0, b_camera, 15.0)
  out = run_radard(frames, 15.0)
  assert scc(out, 1) == [False] * 3 + [True] * 9  # 0.15 s: the 4th frame
  assert not any(scc(out))
  assert lead_one(out) == lead_one(run_radard(without_scc_point(frames), 15.0))  # leadOne as before


@pytest.mark.parametrize("gap,held", [(2, True), (3, False)])
def test_lead_two_holds_2_frames_without_support(gap, held):
  # support goes for `gap` frames (the camera 15 m farther: out of max(6, 30 %)), leadOne stays the vision lead farther away
  frames = scene(20, 30.0, 0.0, lambda k, d: b_camera(k, d, far=15.0 if 6 <= k < 6 + gap else 5.0), 15.0)
  got = scc(run_radard(frames, 15.0), 1)
  assert got[3:6] == [True] * 3
  if held:
    assert all(got[6:])
  else:
    assert got[6:8] == [True, True] and not got[8]
    assert got[9:12] == [False] * 3 and all(got[12:])  # confirmation again: 3 frames after support returns


def test_lead_two_not_before_confirmation_without_support():
  frames = scene(10, 30.0, 0.0, lambda k, d: b_camera(k, d, far=15.0 if k == 2 else 5.0), 15.0)
  got = scc(run_radard(frames, 15.0), 1)
  assert got[:6] == [False] * 6 and all(got[6:])  # the unsupported 3rd frame restarts it


@pytest.mark.parametrize("nearer,leads", [(0.9, False), (1.1, True)])
def test_lead_two_more_than_1m_nearer(nearer, leads):
  frames = scene(8, 30.0, 0.0, lambda k, d: b_camera(k, d, far=nearer), 15.0)
  assert scc(run_radard(frames, 15.0), 1)[3:] == [leads] * 5


def test_lead_two_not_for_a_radar_lead_one_the_camera_sees_elsewhere():
  # group 3 matched to the camera lead (prob 0.9) 8 m beyond the SCC point at 12 m/s: the camera belongs to that car
  v = 15.0
  frames = scene(10, 30.0, 0.0, lambda k, d: cam(0.9, d + 8.0, 12.0), v, extra=lambda k, d: [(9, d + 8.0, 0.0, 12.0 - v)])
  out = run_radard(frames, v)
  assert [ld["radarTrackId"] for ld in lead_one(out)] == [9] * 10
  assert not any(scc(out, 1)) and out == run_radard(without_scc_point(frames), v)


def test_lead_two_keeps_a_nearer_lead_two():
  # the model's 2 s lead is a group 3 track 10 m nearer: leadTwo stays that track
  v = 15.0
  frames = scene(8, 30.0, 0.0, b_camera, v, extra=lambda k, d: [(11, d - 10.0, 0.0, 0.0)])
  frames = [(p, (leads[0], (0.9, p[1][1] + ssl.RADAR_TO_CAMERA, v), NOBODY)) for p, leads in frames]
  out = run_radard(frames, v)
  assert not any(scc(out, 1)) and all(o[1]["radarTrackId"] == 11 for o in out)


# ---- c: closing (KOVA). vEgo 17, a standing SCC point, the camera lead 10 m nearer at prob 0.46 (no vision lead under 0.5)

def c_camera(prob=0.46, v=17.0 - 3.1, near=10.0):
  return lambda k, d: cam(prob, d - near, v)


@pytest.mark.parametrize("cam_v,leads", [(17.0 - 3.1, True), (17.0 - 2.9, False)])
def test_closing_camera_slower_than_vego_minus_3(cam_v, leads):
  frames = scene(10, 60.0, 0.0, c_camera(v=cam_v), 17.0)
  assert scc(run_radard(frames, 17.0)) == [False] * 4 + [leads] * 6  # 5 frames in a row (0.25 s): the 5th


@pytest.mark.parametrize("prob,leads", [(0.29, False), (0.30, True)])
def test_closing_camera_prob(prob, leads):
  frames = scene(10, 60.0, 0.0, c_camera(prob=prob), 17.0)
  assert scc(run_radard(frames, 17.0)) == [False] * 4 + [leads] * 6


@pytest.mark.parametrize("d0,near,leads", [(60.0, 14.9, True), (60.0, 15.1, False), (30.0, 9.9, True), (30.0, 10.1, False)])
def test_closing_distance_25_percent_or_10m(d0, near, leads):
  frames = scene(8, d0, 0.0, c_camera(near=near), 17.0, moving=False)
  assert scc(run_radard(frames, 17.0)) == [False] * 4 + [leads] * 4


@pytest.mark.parametrize("v_lead,leads", [(3.9, True), (-3.9, True), (4.0, False), (-4.0, False)])
def test_closing_only_standing_or_slow(v_lead, leads):
  frames = scene(8, 60.0, v_lead, c_camera(), 17.0, moving=False)
  assert scc(run_radard(frames, 17.0)) == [False] * 4 + [leads] * 4


def test_closing_frames_restart():
  # the 4th frame without the closing camera lead: 5 more in a row
  frames = scene(14, 60.0, 0.0, lambda k, d: cam(0.46 if k != 3 else 0.1, d - 10.0, 13.9), 17.0)
  assert scc(run_radard(frames, 17.0)) == [False] * 8 + [True] * 6


# ---- d: the hold (KOVA)

def held_scene(n=16, at=10, jump=0.0, v_lead_after=0.0, gone=False, extra=lambda k, d: ()):
  """c from the 5th frame, the camera lead gone (prob 0.1) from frame 6; at frame `at` the SCC point jumps by `jump` m, its vLead
  becomes v_lead_after or it is not there (gone). Static distance (no move between frames)."""
  frames = []
  for k in range(n):
    d = 60.0 + (jump if k >= at else 0.0)
    v_lead = v_lead_after if k >= at else 0.0
    spec = cam(0.46 if k < 6 else 0.1, d - 10.0, 13.9)
    points = [] if (gone and k == at) else [(SCC_TRACK_ID, d, 0.0, v_lead - 17.0)]
    frames.append((points + list(extra(k, d)), (spec, NOBODY, NOBODY)))
  return frames


def test_hold_while_the_scc_point_continues():
  assert scc(run_radard(held_scene(), 17.0)) == [False] * 4 + [True] * 12
  # the SCC point not there at frame 6 (the camera lead gone too): held through that one frame and on (HOLD_MISS_FRAMES)
  assert scc(run_radard(held_scene(at=6, gone=True), 17.0))[6:] == [True] * 10


@pytest.mark.parametrize("jump,held", [(3.0, True), (-3.0, True), (3.1, False), (-3.1, False)])
def test_hold_ends_when_the_scc_point_jumps_over_3m(jump, held):
  got = scc(run_radard(held_scene(jump=jump), 17.0))
  assert got[4:10] == [True] * 6
  assert got[10:] == [held] * 6


@pytest.mark.parametrize("v_lead,held", [(3.9, True), (-3.9, True), (4.0, False), (-4.0, False)])
def test_hold_ends_when_the_scc_point_moves(v_lead, held):
  assert scc(run_radard(held_scene(v_lead_after=v_lead), 17.0))[10:] == [held] * 6


def test_hold_ends_with_a_radar_lead_or_without_the_scc_point():
  # group 3 at the SCC point matched to the model lead (prob 0.9) from frame 10 to 12: that track leads, then no hold
  def radar(k, d):
    return [(5, d + 0.2, 0.0, -17.0)] if 10 <= k < 13 else []
  frames = held_scene(extra=radar)
  frames = [(p, ((0.9, p[0][1] + ssl.RADAR_TO_CAMERA, 0.0), NOBODY, NOBODY) if 10 <= k < 13 else leads) for k, (p, leads) in
            enumerate(frames)]
  out = run_radard(frames, 17.0)
  assert scc(out)[4:10] == [True] * 6
  assert [ld["radarTrackId"] for ld in lead_one(out)[10:13]] == [5] * 3
  assert not any(scc(out)[13:])
  # no SCC point for one frame: held through it and after it (HOLD_MISS_FRAMES; the 3rd frame without it ends the hold)
  assert scc(run_radard(held_scene(gone=True), 17.0))[10:] == [True] * 6


def test_hold_ends_when_the_fill_takes_it():
  # a (the camera agrees: standing, prob 0.6 there) takes the lead over from d at frame 8; when the camera goes, nothing holds it
  def camera(k, d):
    return cam(0.46, d - 10.0, 13.9) if k < 6 else (cam(0.6, d, 0.0) if 8 <= k < 10 else cam(0.1, d - 10.0, 13.9))
  got = scc(run_radard(scene(14, 60.0, 0.0, camera, 17.0, moving=False), 17.0))
  assert got[4:10] == [True] * 6 and not any(got[10:])


# ---- the 7df scene and the ones C must leave alone

def test_7df_scene_closing_then_held():
  # 62 km/h, standing car first at 77.5 m, the camera lead at 0.8 of its distance and 50 km/h (prob 0.46): the fill never matches it
  # (the speed), c leads on the 5th frame, d holds when the camera reads it at our speed from frame 10
  v = 62 * KPH

  def camera(k, d):
    return cam(0.46, 0.8 * d, 50 * KPH if k < 10 else v)
  frames = scene(40, 77.5, 0.0, camera, v)
  out = run_radard(frames, v)
  assert scc(out) == [False] * 4 + [True] * 36
  assert out[4][0]["dRel"] == pytest.approx(77.5 - v * DT_MDL * 4, abs=1e-3)
  assert not any(ld["present"] for ld in lead_one(run_radard(without_scc_point(frames), v)))  # before: no lead at all
  # E1 then on the SCC lead once 2.5 m/s^2 is needed (61.3 m at 62 km/h)
  brake = ssl.StoppedLeadBrake()
  on = [brake.update(log.RadarState.LeadData(**ld), v, False) for ld in lead_one(out)]
  first = on.index(True)
  assert lead_one(out)[first]["dRel"] <= 2.0 + v ** 2 / (2 * ssl.BRAKE_ON_DECEL) < lead_one(out)[first - 1]["dRel"]


@pytest.mark.parametrize("v_kph,d0,camera", [
  (50, 40.0, lambda k, d: NOBODY),  # a parked car in the side lane the SCC chose, the camera sees nothing in our lane
  (100, 120.0, lambda k, d: NOBODY),  # an overhead sign
  (80, 70.0, lambda k, d: cam(0.35, d, 80 * KPH)),  # the camera sees a weak 'moving' lead there, at our speed
  (80, 70.0, lambda k, d: cam(0.45, d, 80 * KPH)),
])
def test_no_lead_from_scc_alone_or_a_weak_moving_camera_lead(v_kph, d0, camera):
  v = v_kph * KPH
  frames = scene(40, d0, 0.0, camera, v)
  out = run_radard(frames, v)
  assert not any(scc(out)) and not any(scc(out, 1))
  assert out == run_radard(without_scc_point(frames), v)


# ---- E1: the SCC leadOne only, also under 10 km/h

def planner_sm(lead_one, lead_two, v_ego):
  sm = {
    "carState": car.CarState.new_message(vEgo=v_ego, aEgo=0.0, vCruise=100.0, standstill=False),
    "carControl": car.CarControl.new_message(enabled=True, longActive=True),
    "controlsState": log.ControlsState.new_message(longControlState="pid"),
    "selfdriveState": log.SelfdriveState.new_message(enabled=True, active=True),
    "radarState": log.RadarState.new_message(leadOne=lead_one, leadTwo=lead_two),
    "modelV2": no_model_leads(log.ModelDataV2.new_message()),
    "vehicleParameters": SimpleNamespace(roll=0.0),
  }
  sm["carState"].cruiseState.enabled = True
  sm["modelV2"].action.desiredAcceleration = 2.0
  return sm


class Inputs(dict):
  def all_checks(self, services=None):
    return True


def plan(lead_one, lead_two, v_ego, frames=3):
  cp = car.CarParams.new_message(openpilotLongitudinalControl=True, pcmCruise=False, longitudinalActuatorDelay=0.5)
  planner = LongitudinalPlanner(cp, init_v=v_ego)
  sm = Inputs(planner_sm(lead_one, lead_two, v_ego))
  sm.logMonoTime = dict.fromkeys(sm, 0)
  sm.valid = dict.fromkeys(sm, True)
  sm.alive = dict.fromkeys(sm, True)
  out = []
  for _ in range(frames):
    planner.update(sm)
    pm = MagicMock()
    planner.publish(sm, pm)
    # kova_up10_1215 5부 B: the flag is kovaLongitudinalPlan's, sent just before
    kova = next(c.args[1] for c in pm.send.call_args_list if c.args[0] == "kovaLongitudinalPlan").kovaLongitudinalPlan
    out.append((float(planner.output_a_target), bool(kova.kovaStoppedLeadBrake),
                bool(planner.stopped_lead_brake.active)))
  return out


def test_e1_on_for_an_scc_lead_one_under_10_kph():
  # 9 km/h, a standing car 3 m ahead the camera sees (fill): the SCC leadOne needs 3.1 m/s^2 -> E1, -3.5
  v = 2.5
  frames = scene(3, 3.0, 0.0, lambda k, d: cam(0.5, d, 0.0), v, moving=False)
  ld = lead_one(run_radard(frames, v))[-1]
  assert ld["radarTrackId"] == SCC_TRACK_ID
  for a, flag, active in plan(log.RadarState.LeadData(**ld), log.RadarState.LeadData(), v):
    assert flag and active and a == pytest.approx(ACCEL_MIN)


def test_e1_not_for_an_scc_lead_two():
  # leadTwo SCC (b) 30 m ahead at 54 km/h needs 4.0 m/s^2, leadOne the vision lead 5 m beyond: no E1
  out = run_radard(scene(6, 30.0, 0.0, b_camera, 15.0, moving=False), 15.0)
  lead1, lead2 = out[-1]
  assert lead2["radarTrackId"] == SCC_TRACK_ID and not lead1["radar"]
  assert ssl.stop_decel(15.0, lead2["vLead"], lead2["dRel"]) >= ssl.BRAKE_ON_DECEL
  for _, flag, active in plan(log.RadarState.LeadData(**lead1), log.RadarState.LeadData(**lead2), 15.0):
    assert not flag and not active
  # the same SCC lead as leadOne: E1
  for a, flag, active in plan(log.RadarState.LeadData(**lead2), log.RadarState.LeadData(), 15.0):
    assert flag and active and a == pytest.approx(ACCEL_MIN)
