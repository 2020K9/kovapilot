"""A radar track much slower than us is not newly selected as a cut-in (kova_cutinslow_1207, janpoo 12/07 06:51:14 'A').

000007e6 06:04:27 and 06:07:04 (77 km/h, leftmost lane next to the median strip): ghost points at 5.2-5.9 m/s over ground (about
16 m/s slower than us) came in at 0.4-0.6 m/s from 1.6-2.0 m beside our path and were used as cut-in leads (plan -3.5 m/s^2).
kovapilot/longitudinal/radar_cut_in.py: a new pick needs vRel >= -CUT_IN_MAX_SLOWER; a car already picked is kept when it brakes.
KOVA: 우리보다 초속 8 m 넘게 느린 물체는 끼어드는 차로 새로 고르지 않고, 이미 고른 차는 그 뒤 세게 서도 앞차로 둠.
"""
import pytest

from openpilot.common.realtime import DT_MDL
from openpilot.kovapilot.longitudinal import radar_cut_in as rci
from openpilot.kovapilot.longitudinal.radar_cut_in import CUT_IN_MAX_SLOWER
from openpilot.kovapilot.tests.test_radar_cut_in import World, _run_radard, entering, first_selection

V_EGO = 21.3  # m/s (77 km/h) as in 000007e6
GHOST_V_REL = -15.7  # m/s: track 150, first seen 19.0 m ahead at 5.6 m/s over ground
START_D = 19.0  # m ahead
SIDE = -1.0  # left of our path (World offsets are to the right +)
START = 2.0  # m beside the plan
INWARD = -0.5  # m/s towards our path
LANE_WIDTH = 2.9  # m, the model lane there (2.83-2.99)
FRAMES = 24  # 19.0 m at 15.7 m/s: the ghost passes us after 1.2 s


def _this_pattern(v_rel, frames=FRAMES):
  w = World(v_ego=V_EGO, lane_width=LANE_WIDTH)
  return entering(w, frames, d=START_D, start=START, speed=INWARD, v_rel=v_rel, side=SIDE)


def _ghost_frames(v_rel, n=FRAMES):
  # radard input, radar yRel left +: 2.0 m left of our straight path, moving in at 0.5 m/s, 19 m ahead closing at -v_rel
  return [[(7, START_D + v_rel * DT_MDL * k, START + INWARD * DT_MDL * k, v_rel)] for k in range(n)]


def test_max_slower_is_8_m_s():
  assert CUT_IN_MAX_SLOWER == 8.0


def test_slow_left_object_of_000007e6_is_never_selected():
  assert _this_pattern(GHOST_V_REL) == [None] * FRAMES


def test_same_motion_at_traffic_speed_is_selected():
  out = _this_pattern(-2.0)
  k = first_selection(out)
  assert k is not None and all(s == 7 for s in out[k:])


def test_max_slower_is_the_only_reason(monkeypatch):
  monkeypatch.setattr(rci, "CUT_IN_MAX_SLOWER", 1e9)
  assert first_selection(_this_pattern(GHOST_V_REL)) is not None


@pytest.mark.parametrize("v_rel, picked", [(-(CUT_IN_MAX_SLOWER - 0.1), True), (-CUT_IN_MAX_SLOWER, True),
                                           (-(CUT_IN_MAX_SLOWER + 0.1), False)])
def test_boundary_at_max_slower(v_rel, picked):
  assert (first_selection(_this_pattern(v_rel)) is not None) == picked


def test_picked_car_braking_hard_is_kept():
  w = World(v_ego=V_EGO, lane_width=LANE_WIDTH)
  n = 30
  assert entering(w, n, d=START_D, start=START, speed=INWARD, v_rel=-2.0, side=SIDE)[-1] == 7
  d, offset = START_D - 2.0 * DT_MDL * (n - 1), SIDE * (START + INWARD * DT_MDL * (n - 1))
  # it brakes hard right after the pick: 12 m/s slower than us for 1 s, from 16 m to 4 m
  kept = [w.step([(7, d - 12.0 * DT_MDL * k, offset, -12.0)]) for k in range(1, 21)]
  assert kept == [7] * 20


def test_radard_does_not_lead_with_the_slow_left_object():
  leads = _run_radard(_ghost_frames(GHOST_V_REL), v_ego=V_EGO)
  assert not any(ld.present and ld.radarTrackId == 7 for ld in leads)


def test_radard_slow_left_object_was_the_cut_in_lead_before(monkeypatch):
  monkeypatch.setattr(rci, "CUT_IN_MAX_SLOWER", 1e9)
  leads = _run_radard(_ghost_frames(GHOST_V_REL), v_ego=V_EGO)
  assert any(ld.present and ld.radar and ld.radarTrackId == 7 and ld.modelProb == 0.0 for ld in leads)


def test_radard_leads_with_the_same_motion_at_traffic_speed():
  leads = _run_radard(_ghost_frames(-2.0), v_ego=V_EGO)
  assert any(ld.present and ld.radar and ld.radarTrackId == 7 and ld.modelProb == 0.0 for ld in leads)
