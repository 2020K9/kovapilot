"""kova_sidegap_1205: the side front gap at the lane change start (kovapilot/lateral/auto_lane_change.py
radar_front_gap_short, RadarTrackSource). janpoo 2026-12-05 13:35 (the car slows for the car ahead in the side lane but
does not look at the distance: it starts the lane change quite close to it), 15:49 'A', 16:15 approved (15:56 plan).

A moving car ahead in the side lane nearer than max(10 m, 1.0 s x own speed) now or 2 s from now keeps a start, automatic
or by the nudge, waiting (0.15 s to count, 1.0 s after it no longer is); it is not occupied (no laneChangeBlocked alert, no
cancel of a lane change in progress). Standing and oncoming objects, cars without radar, stale radar data and the lane
change speed are as before.

New behaviour (fail against the code before): test_plan_values, test_gap_rule, test_start_waits_until_the_side_front_car_
is_past_the_gap, test_a_closing_car_counts_its_gap_two_seconds_ahead, test_a_car_moving_away_counts_its_gap_now,
test_the_gap_is_10_m_at_the_least, test_the_nudge_waits_the_same_way, test_the_gap_counts_after_0_15_s[3].
As before (pass against the code before too): the rest. This file reads only names the code before has as well (the new
ones through the module, in the new behaviour tests), so it runs against that code.
"""
from types import SimpleNamespace

import numpy as np
import pytest

from openpilot.cereal import log
from openpilot.common.realtime import DT_MDL
from openpilot.kovapilot.lateral import auto_lane_change as alc_mod
from openpilot.kovapilot.lateral.auto_lane_change import (MODE_AUTO, MODE_NUDGE, RADAR_CLEAR_TIME, RADAR_HOLD_FRAMES, AutoState,
                                                         RadarTrackSource, SideReport)
from openpilot.kovapilot.tests.test_auto_lane_change import LCD, LCS, model
from openpilot.kovapilot.tests.test_blindspot_lane_change_start2_1205 import SpeedScene
from openpilot.kovapilot.tests.test_radar_lane_change import LEFT_LANE_Y, RIGHT_LANE_Y, RadarDrive, point, tracks
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import get_T_FOLLOW

# the plan (janpoo 2026-12-05 15:49 'A'): 1.0 s at the own speed, at least 10 m, also 2 s from now
GAP_TIME, GAP_MIN, GAP_HORIZON = 1.0, 10.0, 2.0
STANDARD = log.LongitudinalPersonality.standard


def gap_limit(v_ego):
  return max(GAP_MIN, GAP_TIME * v_ego)


def drive(kph, **kw):
  d = RadarDrive(**kw)
  d.cs.vEgo = kph / 3.6
  return d


def run_car(d, d_rel, v_rel, seconds, y=LEFT_LANE_Y, track=7):
  """The side-lane car at d_rel, moving at v_rel against the car, for `seconds`; returns where it is then."""
  for _ in range(round(seconds / DT_MDL)):
    d.points = [point(track, d_rel, y, v_rel)]
    d.step()
    d_rel += v_rel * DT_MDL
  return d_rel


def states(d, seconds, pts):
  """(lane change state, reason, laneChangeBlocked) every frame with these points fixed."""
  out = []
  for _ in range(round(seconds / DT_MDL)):
    d.points = list(pts)
    d.step()
    out.append((d.dh.lane_change_state, d.alc.block_reason(d.alc.blinker_dir), d.blocked[-1], d.alc.state))
  return out


# ---- new behaviour ---------------------------------------------------------------------------------------------------

def test_plan_values():
  assert (alc_mod.RADAR_FRONT_GAP_TIME, alc_mod.RADAR_FRONT_GAP_MIN, alc_mod.RADAR_FRONT_GAP_HORIZON) == (1.0, 10.0, 2.0)
  # 50 / 80 / 100 km/h: 13.9 / 22.2 / 27.8 m; 10 m at 36 km/h and below
  assert [round(gap_limit(k / 3.6), 1) for k in (30, 36, 50, 80, 100)] == [10.0, 10.0, 13.9, 22.2, 27.8]


@pytest.mark.parametrize("d_rel,v_rel,kph,short", [
  (8.0, 0.0, 80, True),  # 0.36 s at 80 km/h: allowed 1 s after the turn signal before
  (22.0, 0.0, 80, True),
  (22.5, 0.0, 80, False),
  (5.0, 0.0, 100, True),
  (27.5, 0.0, 100, True),
  (28.0, 0.0, 100, False),
  (15.0, -3.0, 80, True),  # 9 m 2 s from now
  (26.0, -3.0, 80, True),  # 20 m 2 s from now
  (30.0, -3.0, 80, False),  # 24 m 2 s from now
  (15.0, -1.0, 80, True),  # 0.68 s now
  (3.5, 2.6, 80, True),  # moving away: the gap now (0000079f-55)
  (9.5, 0.0, 35, True),
  (10.5, 0.0, 35, False),  # 10 m at the least
  (20.0, -80 / 3.6, 80, False),  # standing still: the 3 m rule only
  (2.0, -80 / 3.6, 80, False),
  (93.0, -31.8, 50, False),  # coming the other way (000007cf 28, 12/03): the 3 m rule only
])
def test_gap_rule(d_rel, v_rel, kph, short):
  assert alc_mod.radar_front_gap_short(d_rel, v_rel, kph / 3.6) is short
  assert alc_mod.radar_front_gap_short(d_rel, v_rel, None) is False


@pytest.mark.parametrize("kph,near", [(50, 8.0), (80, 8.0), (100, 5.0)])
def test_start_waits_until_the_side_front_car_is_past_the_gap(kph, near):
  # a, b: the same speed 8 m (5 m) ahead in the left lane: the automatic start waits, without the alert, until the car is
  # past max(10 m, 1.0 s x speed) and 1 s more
  d = drive(kph)
  limit = gap_limit(d.cs.vEgo)
  d.blinker("left")
  run_car(d, near, 0.0, 3.0)
  assert d.dh.lane_change_state == LCS.preLaneChange
  assert d.alc.block_reason(LCD.left) == "radar_tracks_wait" and d.alc.state == AutoState.waiting
  assert not any(d.blocked) and not d.alc.radar_occupied(LCD.left)
  run_car(d, limit - 0.3, 0.0, 2.0)
  assert d.dh.lane_change_state == LCS.preLaneChange
  run_car(d, limit + 0.3, 0.0, RADAR_CLEAR_TIME - 0.1)
  assert d.dh.lane_change_state == LCS.preLaneChange and d.alc.state == AutoState.waiting
  run_car(d, limit + 0.3, 0.0, 0.2)
  assert d.dh.lane_change_state == LCS.laneChangeStarting


@pytest.mark.parametrize("d_rel,v_rel", [(15.0, -3.0), (26.0, -3.0), (15.0, -1.0)])
def test_a_closing_car_counts_its_gap_two_seconds_ahead(d_rel, v_rel):
  # c: 80 km/h, closing but not within the 3 m / 3 s rule: waits for the gap 2 s from now, no alert
  d = drive(80)
  d.blinker("left")
  out = states(d, 2.0, [point(7, d_rel, LEFT_LANE_Y, v_rel)])
  assert all(s == LCS.preLaneChange for s, *_ in out)
  assert out[-1][1] == "radar_tracks_wait" and not any(b for _, _, b, _ in out)


def test_a_car_moving_away_counts_its_gap_now():
  # d: 3.5 m ahead moving away at 2.6 m/s at 80 km/h: waits for the gap now (22.2 m at 7.2 s), then 1 s
  d = drive(80)
  limit = gap_limit(d.cs.vEgo)
  d.blinker("left")
  d_rel, first_out, start = 3.5, None, None
  for i in range(round(12.0 / DT_MDL)):
    d.points = [point(7, d_rel, LEFT_LANE_Y, 2.6)]
    d.step()
    if first_out is None and d_rel >= limit:
      first_out = i
    if d.dh.lane_change_state == LCS.laneChangeStarting:
      start = i
      break
    d_rel += 2.6 * DT_MDL
  assert first_out is not None and start is not None
  assert start * DT_MDL > 7.0
  assert abs((start - first_out) * DT_MDL - RADAR_CLEAR_TIME) <= DT_MDL + 1e-9
  assert not any(d.blocked)


def test_the_gap_is_10_m_at_the_least():
  # e: 35 km/h (1.0 s = 9.7 m): 10 m
  d = drive(35)
  d.blinker("left")
  run_car(d, 9.5, 0.0, 3.0)
  assert d.dh.lane_change_state == LCS.preLaneChange and d.alc.block_reason(LCD.left) == "radar_tracks_wait"
  run_car(d, 10.5, 0.0, RADAR_CLEAR_TIME - 0.1)
  assert d.dh.lane_change_state == LCS.preLaneChange
  run_car(d, 10.5, 0.0, 0.2)
  assert d.dh.lane_change_state == LCS.laneChangeStarting


@pytest.mark.parametrize("mode", [MODE_NUDGE, MODE_AUTO])
def test_the_nudge_waits_the_same_way(mode):
  # g: the nudge (DesireHelper nudge_allowed -> side_lane_clear) waits for the same gap, without the alert
  d = drive(80, mode=mode)
  limit = gap_limit(d.cs.vEgo)
  run_car(d, 8.0, 0.0, 0.5)  # the car is there before the turn signal (the nudge has no start delay)
  d.blinker("left")
  d.nudge("left")
  run_car(d, 8.0, 0.0, 3.0)
  assert d.dh.lane_change_state == LCS.preLaneChange
  assert d.alc.side_reason(LCD.left) == "radar_tracks_wait" and d.alc.state == AutoState.waiting
  assert not any(d.blocked)
  run_car(d, limit + 0.3, 0.0, RADAR_CLEAR_TIME - 0.1)
  assert d.dh.lane_change_state == LCS.preLaneChange
  run_car(d, limit + 0.3, 0.0, 0.2)
  assert d.dh.lane_change_state == LCS.laneChangeStarting


@pytest.mark.parametrize("frames", [RADAR_HOLD_FRAMES - 1, RADAR_HOLD_FRAMES])
def test_the_gap_counts_after_0_15_s(frames):
  # a car 15 m ahead (within the gap, beyond the lost-near 10 m) seen for 2 frames (a ghost) changes nothing (as before);
  # for 3 frames (0.15 s) the start waits until 1 s after it is gone
  d = drive(80)
  d.blinker("left")
  d.seconds(0.5)
  run_car(d, 15.0, 0.0, frames * DT_MDL)
  d.points = []
  d.seconds(1.2 - 0.5 - frames * DT_MDL)
  waits = frames >= RADAR_HOLD_FRAMES
  assert d.alc.used != waits
  d.seconds(0.6)
  assert d.alc.used  # the automatic lane change started
  assert not any(d.blocked)


# ---- as before (pass against the code before too) ----------------------------------------------------------------------

@pytest.mark.parametrize("kph,pts", [
  (80, [point(7, 20.0, LEFT_LANE_Y, -80 / 3.6)]),  # f: standing still 20 m ahead
  (50, [point(1501, 93.0, LEFT_LANE_Y, -31.8)]),  # f: the other carriageway, 12/03 000007cf 28 (-18 m/s over the ground)
  (80, [point(7, 8.0, RIGHT_LANE_Y, 0.0)]),  # i: the other side's lane
  (80, [point(7, 22.5, LEFT_LANE_Y, 0.0)]),  # past the gap
  (80, [point(7, 30.0, LEFT_LANE_Y, -3.0)]),  # past it 2 s from now too (24 m)
])
def test_objects_the_gap_does_not_count_change_nothing(kph, pts):
  # f, i: the same frames as the drive without the object; the start comes at the start delay
  ref = drive(kph)
  ref.blinker("left")
  expected = states(ref, 3.0, [])
  d = drive(kph)
  d.blinker("left")
  assert states(d, 3.0, pts) == expected
  assert any(s == LCS.laneChangeStarting for s, *_ in expected)


def test_after_the_start_the_gap_does_not_cancel():
  # h: a car within the gap (8 m, the same speed) after the start does not cancel (abort_reason reads occupied, 3 m / 3 s
  # as before); within 3 m it cancels as before. No laneChangeBlocked alert from the gap.
  d = drive(80)
  d.blinker("left")
  d.seconds(1.1)
  assert d.dh.lane_change_state == LCS.laneChangeStarting
  d.lane_change_prob = 0.9
  d.offset = -0.8
  d.step()
  run_car(d, 8.0, 0.0, 2.0, y=LEFT_LANE_Y + 0.8)
  assert d.dh.lane_change_state == LCS.laneChangeStarting and not d.alc.returning
  assert d.alc.abort_reason(LCD.left) == "" and not d.alc.radar_occupied(LCD.left)
  run_car(d, 2.0, 0.0, RADAR_HOLD_FRAMES * DT_MDL, y=LEFT_LANE_Y + 0.8)
  assert d.dh.lane_change_state == LCS.off and d.alc.returning and d.alc.state == AutoState.returning


def test_the_gap_is_no_alert_and_no_blind_spot_input():
  # h: while a car within the gap is there the side is never occupied: laneChangeBlocked and DesireHelper's blind-spot
  # input (radar_occupied) stay off in every frame
  d = drive(80)
  d.blinker("left")
  for _ in range(round(3.0 / DT_MDL)):
    d.points = [point(7, 8.0, LEFT_LANE_Y, 0.0)]
    d.step()
    assert not d.blocked[-1] and not d.alc.radar_occupied(LCD.left) and not d.alc.radar.occupied[0]


@pytest.mark.parametrize("case", ["no_radar_car", "no_message", "canError", "radarFault"])
def test_without_radar_data_the_gap_changes_nothing(case):
  # j: no radar on the car or no current radar data: the same frames as without the car ahead
  def make():
    d = drive(80, radar=case != "no_radar_car")
    if case == "no_message":
      d.send_radar = False
    elif case in ("canError", "radarFault"):
      d.radar_errors = {case: True}
    d.blinker("left")
    return d
  expected = states(make(), 4.0, [])
  assert states(make(), 4.0, [point(7, 8.0, LEFT_LANE_Y, 0.0)]) == expected


def test_without_the_speed_the_gap_changes_nothing():
  # j: without carState.vEgo the radar side is judged as before (ready 1 s after it is clear)
  src = RadarTrackSource(True)
  sm = {"carState": SimpleNamespace(leftBlindspot=False, rightBlindspot=False, blindspotFresh=True),
        "radarTracks": tracks([point(7, 8.0, LEFT_LANE_Y, 0.0)])}
  for i in range(round(RADAR_CLEAR_TIME / DT_MDL) + 2):
    src.update(sm, model())
    assert src.report(None, 0) == SideReport("radar_tracks", True, False, (i + 1) * DT_MDL >= RADAR_CLEAR_TIME)


# k: the lane change speed while the start waits: the function before (kovapilot/longitudinal/lane_change_speed.py, the
# side front fit, copied here) every frame, for as long as the wait lasts; stock cruise (no lane change speed) does not slow.
BEFORE_STOP_DISTANCE, BEFORE_GAP_CLOSE_TIME, BEFORE_REL_SPEED_MAX = 6.0, 4.0, 3.0
BEFORE_DROP_MAX, BEFORE_MIN_SPEED, BEFORE_SEEN_FRAMES = 20 / 3.6, 35 / 3.6, 3


def before_front_speed(d_rel, v_other, t_follow):
  return v_other + float(np.clip((d_rel - (BEFORE_STOP_DISTANCE + t_follow * v_other)) / BEFORE_GAP_CLOSE_TIME,
                                 -BEFORE_REL_SPEED_MAX, BEFORE_REL_SPEED_MAX))


@pytest.mark.parametrize("kph,near", [(80, 8.0), (100, 5.0), (80, 15.0)])
def test_the_lane_change_speed_while_waiting_is_the_function_before(kph, near):
  v0 = kph / 3.6
  r = SpeedScene(v0, v0, phase="wait", bsm=(0.0, 0.0), front=(near, v0), duration=8.0).run()
  x = DT_MDL * (np.cumsum(r["v"]) - r["v"][0])  # where the car is at each frame (SpeedScene moves it after the frame)
  gap = near + v0 * r["t"] - x
  low = max(v0 - BEFORE_DROP_MAX, BEFORE_MIN_SPEED)
  expected = np.array([max(before_front_speed(g, v0, get_T_FOLLOW(STANDARD)), low) for g in gap])
  n = BEFORE_SEEN_FRAMES - 1
  assert np.isnan(r["cap"][:n]).all()
  # the radar and car state fields are float32 (about 1e-6 m/s here): a pin to 1e-5 m/s
  np.testing.assert_allclose(r["cap"][n:], expected[n:], rtol=0, atol=1e-5)
  assert set(r["reason"][n:]) == {"front"}
  assert -1.0 - 1e-6 <= r["a"].min() < -0.5  # it slows within ACCEL_MIN (-1.0 m/s^2) while the start waits
  assert gap[-1] > gap[0] + 5.0  # the gap opens while it waits
  stock = SpeedScene(v0, v0, phase="wait", bsm=(0.0, 0.0), front=(near, v0), duration=8.0).baseline()
  assert not np.isfinite(stock["cap"]).any() and stock["a"].min() >= -0.05
