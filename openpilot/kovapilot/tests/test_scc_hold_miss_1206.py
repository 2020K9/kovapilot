"""KOVA kova_hold_1206 (정할 것 1 B — janpoo 답 전에 재려고 만든 가지 kova/hold01-1206, 넣지 않음): d holds through up to
HOLD_MISS_FRAMES (2 = 0.10 s) frames in a row without its SCC point.

kovapilot/longitudinal/stopped_scc_lead.py ClosingScc: once c has caught the standing SCC point and d holds it, a frame without the SCC
point (radard has no track for it) keeps it leadOne as last seen (its distance and speed, as SccLeadTwo goes on with its object through
up to TWO_SUPPORT_HOLD_FRAMES frames without support), up to HOLD_MISS_FRAMES in a row, and the c count is not reset; the next such frame
ends d as before; a point back more than HOLD_MAX_JUMP from the last held distance, or no longer standing, ends it as before. a (the fill),
c before it holds and a radar-matched lead are as before; E1 and its 0.2 s release run on that leadOne by their own rules.
KOVA: d 쥠 중 SCC 점 1·2프레임 빠짐 쥠(마지막 값) · 3프레임째 놓음 · 돌아온 점이 3 m 넘게 다르거나 움직이면 놓음 · a·c·레이더 앞차 그대로 ·
E1·0.2초 풀림 그대로."""
from types import SimpleNamespace

import pytest
from opendbc.car.hyundai.radar_interface import SCC_TRACK_ID
from opendbc.car.interfaces import ACCEL_MIN

from openpilot.cereal import log
from openpilot.common.realtime import DT_MDL
from openpilot.kovapilot.longitudinal import stopped_scc_lead as ssl
from openpilot.kovapilot.tests.test_e1_release_1206 import expected_release, run_planner
from openpilot.kovapilot.tests.test_scc_lead_c_1206 import NOBODY, cam, lead_one, run_radard, scc, scene

KPH = 1 / 3.6
V = 17.0  # m/s


def gap_scene(gap, at=10, n=18, back_jump=0.0, back_v_lead=0.0, moving=False, d0=60.0, v=V):
  """c from the 5th frame (camera prob 0.46, 10 m nearer, 3.1 m/s slower than vEgo: closing in), the camera lead weak (0.1) from frame 6
  so only d holds; the standing SCC point missing for `gap` frames from frame `at`, then back `back_jump` m from where it is with vLead
  back_v_lead. moving: nearer by vEgo DT_MDL each frame."""
  frames, d = [], d0
  for k in range(n):
    spec = cam(0.46 if k < 6 else 0.1, d - 10.0, v - 3.1)
    if at <= k < at + gap:
      points = []
    elif k >= at + gap:
      points = [(SCC_TRACK_ID, d + back_jump, 0.0, back_v_lead - v)]
    else:
      points = [(SCC_TRACK_ID, d, 0.0, -v)]
    frames.append((points, (spec, NOBODY, NOBODY)))
    if moving:
      d -= v * DT_MDL
  return frames


def test_constant():
  assert ssl.HOLD_MISS_FRAMES == 2


@pytest.mark.parametrize("gap", [1, 2])
def test_one_or_two_missing_frames_held_as_last_seen(gap):
  out = run_radard(gap_scene(gap), V)
  assert scc(out) == [False] * 4 + [True] * 14
  before = lead_one(out)[9]
  for ld in lead_one(out)[10:10 + gap]:
    assert ld["radarTrackId"] == SCC_TRACK_ID
    assert (ld["dRel"], ld["vLead"], ld["vRel"], ld["yRel"]) == (before["dRel"], before["vLead"], before["vRel"], before["yRel"])


def test_third_missing_frame_ends_the_hold():
  got = scc(run_radard(gap_scene(3), V))
  assert got[:12] == [False] * 4 + [True] * 8  # frames 10 and 11 held
  assert not any(got[12:])  # the 3rd frame without it ends d; the weak camera lead never catches it again (c)


def test_moving_point_held_then_back_within_3m():
  # closing at 17 m/s: two frames at the last seen distance, back 3 x 0.85 = 2.55 m nearer than that (under 3 m): held on
  out = run_radard(gap_scene(2, moving=True), V)
  assert scc(out) == [False] * 4 + [True] * 14
  ld = lead_one(out)
  assert ld[10]["dRel"] == ld[11]["dRel"] == ld[9]["dRel"]
  assert ld[12]["dRel"] == pytest.approx(ld[9]["dRel"] - 3 * V * DT_MDL, abs=1e-6)


@pytest.mark.parametrize("jump,held", [(3.0, True), (-3.0, True), (3.1, False), (-3.1, False)])
def test_point_back_elsewhere_ends_the_hold(jump, held):
  got = scc(run_radard(gap_scene(1, back_jump=jump), V))
  assert got[4:11] == [True] * 7
  assert got[11:] == [held] * 7


@pytest.mark.parametrize("v_lead,held", [(3.9, True), (-3.9, True), (4.0, False), (-4.0, False)])
def test_point_back_moving_ends_the_hold(v_lead, held):
  got = scc(run_radard(gap_scene(1, back_v_lead=v_lead), V))
  assert got[4:11] == [True] * 7
  assert got[11:] == [held] * 7


def test_gap_keeps_the_c_count():
  # ClosingScc alone: the c count, the held distance and the point stay through the gap; the 3rd frame ends d and resets them as before
  closing = ssl.ClosingScc()
  c = ssl.CameraLead(0.46, 50.0, V - 3.1, 1.0, 1.0)
  pt = SimpleNamespace(dRel=60.0, vLead=0.0)
  assert [closing.update(pt, c, V) for _ in range(6)] == [False] * 4 + [True] * 2 and closing.frames == 6
  assert [closing.update(None, c, V) for _ in range(2)] == [True, True]
  assert closing.frames == 6 and closing.held == 60.0 and closing.track is pt and closing.missed == 2
  assert closing.update(pt, c, V) and closing.frames == 7 and closing.missed == 0  # back: held, counting on
  assert [closing.update(None, c, V) for _ in range(3)] == [True, True, False]
  assert closing.frames == 0 and closing.held is None and closing.track is None and closing.missed == 0


def test_fill_and_c_before_the_hold_as_before():
  # a (the fill: an SCC point at 4.5 m/s the camera agrees with): a frame without the point is no SCC lead, the next one is again
  v = 12.0
  frames = scene(10, 40.0, 4.5, lambda k, d: cam(0.6, d, 4.5), v)
  frames = [([] if k == 5 else p, leads) for k, (p, leads) in enumerate(frames)]
  assert scc(run_radard(frames, v)) == [True] * 5 + [False] + [True] * 4
  # c before it holds: a frame without the point starts the count again (5 more frames in a row)
  frames = scene(14, 60.0, 0.0, lambda k, d: cam(0.46, d - 10.0, V - 3.1), V)
  frames = [([] if k == 3 else p, leads) for k, (p, leads) in enumerate(frames)]
  assert scc(run_radard(frames, V)) == [False] * 8 + [True] * 6


def test_radar_lead_in_the_gap_ends_the_hold_as_before():
  frames = gap_scene(1)
  frames[10] = ([(5, 60.2, 0.0, -V)], ((0.9, 60.2 + ssl.RADAR_TO_CAMERA, 0.0), NOBODY, NOBODY))
  out = run_radard(frames, V)
  assert lead_one(out)[10]["radarTrackId"] == 5
  assert not any(scc(out)[11:])


def e1_leads(gap, at=8, n=20):
  """62 km/h: c catches a standing SCC point 50 m ahead on the 5th frame (stopping 2 m before it needs 3.1 m/s^2: E1), the camera lead
  weak from frame 6; the SCC point missing for `gap` frames from frame `at`. leadOne per frame from radard (static: an open loop)."""
  v = 62 * KPH
  return [log.RadarState.LeadData(**ld) for ld in lead_one(run_radard(gap_scene(gap, at=at, n=n, d0=50.0, v=v), v))], v


@pytest.mark.parametrize("gap", [1, 2])
def test_e1_on_through_the_gap(gap):
  leads, v = e1_leads(gap)
  assert [ld.radarTrackId == SCC_TRACK_ID for ld in leads] == [False] * 4 + [True] * 16
  out = run_planner(leads, v)
  assert not any(o.e1 for o in out[:4])
  assert all(o.e1 and o.flag and o.fcw and o.a == pytest.approx(ACCEL_MIN) for o in out[4:])


def test_e1_released_by_its_rule_when_the_hold_ends():
  # the 3rd frame without the point (frame 10): no SCC lead -> E1 off in that frame, the plan over 0.2 s to the ordinary one
  leads, v = e1_leads(3)
  assert [ld.radarTrackId == SCC_TRACK_ID for ld in leads] == [False] * 4 + [True] * 6 + [False] * 10
  out = run_planner(leads, v)
  assert all(o.e1 and o.flag and o.a == pytest.approx(ACCEL_MIN) for o in out[4:10])
  assert not any(o.e1 or o.flag or o.fcw for o in out[10:])
  assert [o.a for o in out[10:]] == pytest.approx(expected_release(out, 10), abs=1e-6)
