"""KOVA kova_lcfix_1206 (가): the rear cell end value (janpoo 2026-12-06 lcclear: the side lane was clear and the automatic
lane change did not start). In the received rlogs the stock rear cell read 24.9 m (raw 249) fixed for up to 28.5 s, an end
value like 25.0 m (raw 250), while a car closing in passes 24.9 m within 0.3 s (kova_lcclear2_1206 RESULT2 1). Decision 1
with no answer -> A: 24.9 and 25.0 m are far (no wait), 24.8 m and nearer keep the start waiting as before
(rear_cells_wait). The near and closing block (10 m, 3 m within 3 s), the blind-spot and radar sources and the cancel in
progress are as before.

The values are written out here (not imported) so this file also runs against the code before the change: the 24.9 m start
and the first waiting frame of a closing car fail there, the rest (24.8 m, 25.0 m, near, closing, cancel, blind spot, radar)
pass there too.
KOVA: 뒤 칸 24.9 m는 끝값(안 기다림), 24.8 m 이하만 기다림. 가까움·빨리 다가옴·진행 중 취소·후측방·레이더는 그대로.
"""
from types import SimpleNamespace

import pytest

from openpilot.common.realtime import DT_MDL
from openpilot.kovapilot.lateral.auto_lane_change import RearCellSource
from openpilot.kovapilot.tests.test_auto_lane_change import LCD, LCS, Drive, drive_into_change
from openpilot.kovapilot.tests.test_radar_lane_change import LEFT_LANE_Y, RadarDrive, point
from openpilot.kovapilot.tests.test_rear_cell_lane_change import cell, cells

FAR_WAIT_M = 24.8  # the farthest reading that keeps a start waiting (raw 248)
END_VALUES_M = (24.9, 25.0)  # raw 249 and 250: end values
START_DELAY_S = 1.0  # standard personality
KEEP_S = 1.0  # REAR_CELL_KEEP_TIME (unchanged)
HOLD_FRAMES = 3  # REAR_CELL_HOLD_FRAMES (unchanged)
RATE_FRAMES = 10  # REAR_CELL_RATE_FRAMES (unchanged)
BLINDSPOT_CLEAR_S = 3.0  # BLINDSPOT_CLEAR_TIME (unchanged)


def first_start(d):
  return next((i for i, s in enumerate(d.states) if s[0] == LCS.laneChangeStarting), None)


def waiting_frames(distances, side=0):
  """RearCellSource.waiting on that side for one trusted rear cell reading per model frame."""
  src = RearCellSource()
  out = []
  for distance in distances:
    rear = cell(True, distance) if distance is not None else cell()
    src.update(SimpleNamespace(sideCells=cells(left=rear) if side == 0 else cells(right=rear)))
    out.append((src.waiting[side], src.occupied[side]))
  return out


# ---- new: 24.9 m is an end value

@pytest.mark.parametrize("side", ["left", "right"])
def test_24_9_m_does_not_keep_the_start_waiting(side):
  d = Drive()
  d.cs.sideCells = cells(left=cell(True, 24.9)) if side == "left" else cells(right=cell(True, 24.9))
  d.blinker(side)
  d.seconds(2.0)
  start = first_start(d)
  assert start is not None and start * DT_MDL == pytest.approx(START_DELAY_S, abs=DT_MDL)


def test_a_closing_car_waits_from_its_24_8_m_frame():
  # 25.0 -> 24.9 -> 24.8 -> ...: the hold counts from the 24.8 m reading, HOLD_FRAMES readings, then the start waits
  seq = [25.0] * 5 + [24.9, 24.8, 24.7, 24.6, 24.5, 24.4]
  waiting = [w for w, _ in waiting_frames(seq)]
  first = waiting.index(True)
  assert not any(waiting[:first])
  assert seq[first - HOLD_FRAMES + 1] == FAR_WAIT_M  # the first reading counted is the 24.8 m one
  assert all(waiting[first:])


# ---- as before (also with the code before the change)

def test_24_8_m_keeps_the_start_waiting():
  d = Drive()
  d.cs.sideCells = cells(left=cell(True, FAR_WAIT_M))
  d.blinker("left")
  d.seconds(4.0)
  assert d.dh.lane_change_state == LCS.preLaneChange
  assert d.alc.block_reason(LCD.left) == "rear_cells_wait"
  assert first_start(d) is None
  d.cs.sideCells = cells()  # the car behind has gone: KEEP_S after it, the start comes
  d.seconds(KEEP_S - DT_MDL)
  assert d.dh.lane_change_state == LCS.preLaneChange
  d.seconds(3 * DT_MDL)
  assert d.dh.lane_change_state == LCS.laneChangeStarting


def test_25_0_m_does_not_keep_the_start_waiting():
  d = Drive()
  d.cs.sideCells = cells(left=cell(True, 25.0))
  d.blinker("left")
  d.seconds(2.0)
  start = first_start(d)
  assert start is not None and start * DT_MDL == pytest.approx(START_DELAY_S, abs=DT_MDL)


def test_a_near_car_behind_blocks_as_before():
  # within 10 m whatever its speed: occupied (rear_cells), held REAR_CELL_HOLD_FRAMES and kept REAR_CELL_KEEP_TIME
  frames = waiting_frames([9.9] * 6 + [None] * 30)
  occupied = [o for _, o in frames]
  assert occupied.index(True) == HOLD_FRAMES - 1 and all(occupied[HOLD_FRAMES - 1:6])
  gone = 6
  last = max(i for i, o in enumerate(occupied) if o)
  assert (last - gone + 1) * DT_MDL == pytest.approx(KEEP_S, abs=DT_MDL)
  d = Drive()
  d.cs.sideCells = cells(left=cell(True, 9.9))
  d.blinker("left")
  d.seconds(3.0)
  assert d.dh.lane_change_state == LCS.preLaneChange and d.alc.side_reason(LCD.left) == "rear_cells"
  assert d.alc.rear_cell_occupied(LCD.left)


def test_a_car_closing_within_3_s_blocks_as_before():
  # 20 m closing at 6 m/s (2 m within 3 s): occupied once the closing speed is known (RATE_FRAMES + 1 readings), held 3
  frames = waiting_frames([20.0 - 6.0 * DT_MDL * i for i in range(30)])
  occupied = [o for _, o in frames]
  assert occupied.index(True) == RATE_FRAMES + HOLD_FRAMES - 1


def test_the_cancel_in_progress_as_before():
  # a car within 25 m not closing does not cancel a lane change in progress; a near one does (steers back)
  d = Drive()
  drive_into_change(d)
  d.offset = -0.8
  d.step()
  d.cs.sideCells = cells(left=cell(True, FAR_WAIT_M))
  d.seconds(0.5)
  assert d.dh.lane_change_state == LCS.laneChangeStarting and not d.alc.returning
  d.cs.sideCells = cells(left=cell(True, 5.0))
  d.seconds(0.2)
  assert d.alc.returning and d.dh.lane_change_state == LCS.off


def test_the_blind_spot_as_before():
  d = Drive()
  d.cs.sideCells = cells(left=cell(True, 25.0))
  d.cs.leftBlindspot = True
  d.blinker("left")
  d.seconds(2.0)
  assert d.dh.lane_change_state == LCS.preLaneChange and d.alc.side_reason(LCD.left) == "blindspot"
  d.cs.leftBlindspot = False
  d.seconds(BLINDSPOT_CLEAR_S - DT_MDL)
  assert d.dh.lane_change_state == LCS.preLaneChange and d.alc.side_reason(LCD.left) == "blindspot_wait"
  d.seconds(3 * DT_MDL)
  assert d.dh.lane_change_state == LCS.laneChangeStarting


def test_a_radar_object_beside_as_before():
  d = RadarDrive()
  d.cs.sideCells = cells(left=cell(True, 25.0))
  d.points = [point(7, 1.0, LEFT_LANE_Y, 0.0)]
  d.cs.leftBlinker = True
  d.seconds(2.0)
  assert d.dh.lane_change_state == LCS.preLaneChange and d.alc.side_reason(LCD.left) == "radar_tracks"
  assert d.blocked[-1]  # the stock laneChangeBlocked alert
