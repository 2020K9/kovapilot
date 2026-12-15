"""KOVA lane change safety (janpoo 2026-11-29 19:50, "나머지는 너가 안전을 위한 판단으로 해줘"): a lane change started by the
nudge is watched until it crosses like an automatic one (blind-spot monitor, side radar object, stock rear cell), the driver
wins while steering that way, and the blind spot must have been clear 2 s (carrot) before a start.

KOVA 차선 변경 안전(janpoo 11/29 19:50 맡김): 핸들로 시작한 차선 변경도 넘어가기 전까지 BSM·옆 레이더 차·뒤 칸을 계속 보고
생기면 취소·원래 차선으로. 운전자가 그쪽으로 계속 밀면 운전자 우선(반대로 끌지 않음). BSM 꺼진 뒤 2초(carrot과 같음)."""
from types import SimpleNamespace

import pytest

from openpilot.cereal import log
from openpilot.common.realtime import DT_MDL
from openpilot.kovapilot.lateral.auto_lane_change import (BLINDSPOT_CLEAR_TIME, DRIVER_PUSH_HOLD_TIME, MODE_AUTO, MODE_NUDGE,
                                                         OPPOSITE_STEER_TIME, OPPOSITE_STEER_TORQUE,
                                                         RADAR_HOLD_FRAMES, REAR_CELL_HOLD_FRAMES, AutoLaneChange, AutoState,
                                                         side_cells_on_stock_highway)
from openpilot.kovapilot.tests.test_auto_lane_change import LANE_WIDTH, Drive, car_params, model
from openpilot.kovapilot.tests.test_radar_lane_change import LEFT_LANE_Y, RIGHT_LANE_Y, RadarDrive, point
from openpilot.kovapilot.tests.test_rear_cell_lane_change import CellDrive, cell, cells

LCS = log.LaneChangeState
LCD = log.LaneChangeDirection
PUSH_FRAMES = round(DRIVER_PUSH_HOLD_TIME / DT_MDL)


def nudge_start(d, side="left"):
  """Blinker, the driver nudges that way, the lane change starts; the driver lets go of the wheel."""
  d.blinker(side)
  d.step()
  d.cs.steeringPressed, d.cs.steeringTorque = True, (1.0 if side == "left" else -1.0)
  d.step()
  assert d.dh.lane_change_state == LCS.laneChangeStarting and d.alc.active_dir != LCD.none and not d.alc.active_auto
  d.cs.steeringPressed, d.cs.steeringTorque = False, 0.0
  d.lane_change_prob = 0.9
  d.offset = -0.5 if side == "left" else 0.5
  d.step(PUSH_FRAMES)  # the driver's push has ended
  assert d.dh.lane_change_state == LCS.laneChangeStarting


def test_constants():
  # kova_bsmlcfix_1204 3 A (janpoo 2026-12-04 20:48): BLINDSPOT_CLEAR_TIME 3.0 s
  assert BLINDSPOT_CLEAR_TIME == 3.0
  assert DRIVER_PUSH_HOLD_TIME == pytest.approx(0.2)


@pytest.mark.parametrize("mode", [MODE_NUDGE, MODE_AUTO])
@pytest.mark.parametrize("side", ["left", "right"])
def test_nudge_change_blindspot_cancels_and_returns(mode, side):
  d = Drive(mode=mode)
  nudge_start(d, side)
  if side == "left":
    d.cs.leftBlindspot = True
  else:
    d.cs.rightBlindspot = True
  d.step()
  assert d.dh.lane_change_state == LCS.off and d.alc.returning and d.alc.state == AutoState.returning
  k = d.alc.return_curvature(model(d.offset), d.cs.vEgo)
  # back towards the original lane centre: openpilot curvature grows to the right (3c10de203 sign)
  assert k is not None and (k > 0 if side == "left" else k < 0)
  d.offset, d.lane_change_prob = 0.05, 0.0
  d.seconds(1.1)
  assert not d.alc.returning


def test_nudge_change_other_side_blindspot_does_not_cancel():
  d = Drive(mode=MODE_NUDGE)
  nudge_start(d, "left")
  d.cs.rightBlindspot = True
  d.seconds(1.0)
  assert d.dh.lane_change_state == LCS.laneChangeStarting and not d.alc.returning


def test_nudge_change_driver_keeps_pushing_wins():
  # the driver keeps steering into the lane while the blind-spot warning is on: openpilot does not pull back
  d = Drive(mode=MODE_NUDGE)
  d.blinker("left")
  d.step()
  d.cs.steeringPressed, d.cs.steeringTorque = True, 1.0
  d.step()
  assert d.dh.lane_change_state == LCS.laneChangeStarting
  d.lane_change_prob, d.offset = 0.9, -0.5
  d.cs.leftBlindspot = True
  d.seconds(1.0)
  assert d.dh.lane_change_state == LCS.laneChangeStarting and not d.alc.returning
  # a short release (0.15 s) of the steering-pressed flag while holding the wheel does not count as letting go
  d.cs.steeringPressed = False
  d.step(PUSH_FRAMES - 1)
  d.cs.steeringPressed = True
  d.step()
  assert d.dh.lane_change_state == LCS.laneChangeStarting and not d.alc.returning
  # the driver lets go before crossing: cancelled, back to the original lane
  d.cs.steeringPressed, d.cs.steeringTorque = False, 0.0
  d.step(PUSH_FRAMES - 1)
  assert d.dh.lane_change_state == LCS.laneChangeStarting
  d.step()
  assert d.dh.lane_change_state == LCS.off and d.alc.returning


def test_nudge_change_driver_pushes_through_and_crosses():
  # 0000079f segment 58: the driver pushed through a warning that came on during the change and finished it
  d = Drive(mode=MODE_NUDGE)
  d.blinker("left")
  d.step()
  d.cs.steeringPressed, d.cs.steeringTorque = True, 1.0
  d.step()
  d.lane_change_prob = 0.9
  d.cs.leftBlindspot = True
  for offset in (-0.6, -1.2, -1.7):
    d.offset = offset
    d.step()
  d.offset = LANE_WIDTH - 1.9
  d.step()
  assert d.alc.crossed
  d.cs.steeringPressed, d.cs.steeringTorque = False, 0.0
  d.seconds(1.0)
  assert d.dh.lane_change_state == LCS.laneChangeStarting and not d.alc.returning


def test_return_ends_when_the_driver_steers_back_that_way():
  # cancelled lane change returning: the driver steers towards the cancelled side again, the return stops pulling
  d = Drive(mode=MODE_NUDGE)
  nudge_start(d, "left")
  d.cs.leftBlindspot = True
  d.step()
  assert d.alc.returning
  d.step(5)
  assert d.alc.returning
  d.cs.steeringPressed, d.cs.steeringTorque = True, 1.0
  d.step()
  assert not d.alc.returning and d.alc.return_curvature(model(d.offset), d.cs.vEgo) is None


def test_return_continues_when_the_driver_steers_back_to_the_original_lane():
  d = Drive(mode=MODE_NUDGE)
  nudge_start(d, "left")
  d.cs.leftBlindspot = True
  d.step()
  d.cs.steeringPressed, d.cs.steeringTorque = True, -1.0  # to the right, the original lane
  d.step(5)
  assert d.alc.returning


def test_auto_change_driver_pushing_wins():
  # also an automatic lane change: while the driver steers into the target lane a side car does not pull it back
  d = Drive()
  d.blinker("left")
  d.seconds(1.1)
  assert d.dh.lane_change_state == LCS.laneChangeStarting and d.alc.active_auto
  d.lane_change_prob, d.offset = 0.9, -0.5
  d.cs.steeringPressed, d.cs.steeringTorque = True, 1.0
  d.step()
  d.cs.leftBlindspot = True
  d.step(5)
  assert d.dh.lane_change_state == LCS.laneChangeStarting and not d.alc.returning
  d.cs.steeringPressed, d.cs.steeringTorque = False, 0.0
  d.step(PUSH_FRAMES)
  assert d.dh.lane_change_state == LCS.off and d.alc.returning


@pytest.mark.parametrize("what", ["brake", "stale", "cruise_off"])
def test_nudge_change_not_cancelled_by_driver_actions(what):
  # the driver drives a nudge lane change: braking, a stale blind-spot frame or always-on steering without cruise do not
  # cancel it (an automatic one is cancelled by these: test_cancel_during_change_returns)
  d = Drive(mode=MODE_NUDGE)
  nudge_start(d, "right")
  if what == "brake":
    d.cs.brakePressed = True
  elif what == "stale":
    d.cs.blindspotFresh = False
  else:
    d.cc.enabled = False
  d.seconds(1.0)
  assert d.dh.lane_change_state == LCS.laneChangeStarting and not d.alc.returning


def test_nudge_change_opposite_steer_cancels():
  d = Drive(mode=MODE_NUDGE)
  nudge_start(d, "right")
  # left torque during a right lane change, OPPOSITE_STEER_TORQUE for OPPOSITE_STEER_TIME (kova_lcfix_1203)
  d.cs.steeringPressed, d.cs.steeringTorque = True, float(OPPOSITE_STEER_TORQUE)
  for _ in range(round(OPPOSITE_STEER_TIME / DT_MDL) - 1):
    d.step()
    assert d.dh.lane_change_state == LCS.laneChangeStarting
  d.step()
  assert d.dh.lane_change_state == LCS.off and d.alc.returning


def test_nudge_change_radar_object_cancels():
  d = RadarDrive(mode=MODE_NUDGE)
  nudge_start(d, "right")
  d.points = [point(9, 15.0, RIGHT_LANE_Y - 0.5, -9.0)]  # closing fast in the target lane
  d.step(RADAR_HOLD_FRAMES - 1)
  assert d.dh.lane_change_state == LCS.laneChangeStarting
  d.step()
  assert d.dh.lane_change_state == LCS.off and d.alc.returning


def test_nudge_change_radar_object_other_side_does_not_cancel():
  d = RadarDrive(mode=MODE_NUDGE)
  nudge_start(d, "right")
  d.points = [point(9, 0.0, LEFT_LANE_Y, 0.0)]
  d.seconds(1.0)
  assert d.dh.lane_change_state == LCS.laneChangeStarting and not d.alc.returning


def test_nudge_change_rear_cell_cancels():
  d = CellDrive(mode=MODE_NUDGE)
  nudge_start(d, "left")
  d.cs.sideCells = cells(left=cell(True, 6.0))
  d.step(REAR_CELL_HOLD_FRAMES - 1)
  assert d.dh.lane_change_state == LCS.laneChangeStarting
  d.step()
  assert d.dh.lane_change_state == LCS.off and d.alc.returning


@pytest.mark.parametrize("bad", [cells(hda=0, left=cell(True, 6.0)), cells(fresh=False, left=cell(True, 6.0))])
def test_nudge_change_untrusted_rear_cell_changes_nothing(bad):
  # fail-safe: an untrusted cell is never read as a car or as a clear lane
  d = CellDrive(mode=MODE_NUDGE)
  nudge_start(d, "left")
  d.cs.sideCells = bad
  d.seconds(1.0)
  assert d.dh.lane_change_state == LCS.laneChangeStarting and not d.alc.returning


def test_without_blindspot_monitor_nudge_is_stock():
  d = Drive(mode=MODE_NUDGE, bsm=False)
  d.blinker("left")
  d.step()
  d.cs.steeringPressed, d.cs.steeringTorque = True, 1.0
  d.step()
  assert d.dh.lane_change_state == LCS.laneChangeStarting and d.alc.active_dir == LCD.none
  d.cs.steeringPressed = False
  d.lane_change_prob = 0.9
  d.cs.leftBlindspot = True
  d.seconds(1.0)
  assert d.dh.lane_change_state == LCS.laneChangeStarting and not d.alc.returning


@pytest.mark.parametrize("mode", [MODE_NUDGE, MODE_AUTO])
def test_blindspot_two_seconds_closed_loop(mode):
  # the blind-spot warning goes off while the blinker is on: no start before 2.0 s, a start right after
  d = Drive(mode=mode)
  d.cs.leftBlindspot = True
  d.blinker("left")
  d.seconds(1.5)
  if mode == MODE_NUDGE:
    d.cs.steeringPressed, d.cs.steeringTorque = True, 1.0
  d.cs.leftBlindspot = False
  first = len(d.states)
  d.seconds(3.0)
  start = next(i for i, s in enumerate(d.states) if i >= first and s[0] == LCS.laneChangeStarting)
  assert (start - first + 1) * DT_MDL == pytest.approx(BLINDSPOT_CLEAR_TIME, abs=DT_MDL)


def test_blindspot_flicker_restarts_the_two_seconds():
  d = Drive()
  d.blinker("left")
  d.cs.leftBlindspot = True
  d.step()
  for _ in range(3):  # off 1.5 s, on 0.05 s
    d.cs.leftBlindspot = False
    d.seconds(1.5)
    assert d.dh.lane_change_state == LCS.preLaneChange
    d.cs.leftBlindspot = True
    d.step()
  d.cs.leftBlindspot = False
  d.seconds(1.9)
  assert d.dh.lane_change_state == LCS.preLaneChange
  d.seconds(0.2)
  # kova_bsmlcfix_1204 3 A (janpoo 2026-12-04 20:48): BLINDSPOT_CLEAR_TIME 3.0 s: 2.1 s after the last warning it still waits
  assert d.dh.lane_change_state == LCS.preLaneChange


def test_scene_like_000007ab_18_waits_two_seconds():
  # like 2026-11-29 17:44:40 (drive 000007ab segment 18): a car 3.5 m/s slower beside the car on the left, lost by the
  # radar, then the blind-spot warning: 1.9 s after the warning went off the automatic start still waits (1 s before)
  d = RadarDrive()
  d.blinker("left")
  for i in range(20):
    d.points = [point(2381, max(10.0 - 0.18 * i, 0.0), LEFT_LANE_Y, -3.5)]
    d.step()
  d.points = []
  d.seconds(0.9)
  d.cs.leftBlindspot = True
  d.seconds(2.0)
  d.cs.leftBlindspot = False
  d.seconds(1.9)
  assert d.dh.lane_change_state == LCS.preLaneChange
  d.seconds(0.15)
  # kova_bsmlcfix_1204 3 A (janpoo 2026-12-04 20:48): BLINDSPOT_CLEAR_TIME 3.0 s: 2.05 s after the warning it still waits
  assert d.dh.lane_change_state == LCS.preLaneChange


def test_alc_api_unchanged_without_bsm_car():
  alc = AutoLaneChange(car_params(False), mode=MODE_NUDGE)
  alc.nudge_started(LCD.left)
  assert alc.active_dir == LCD.none and not alc.returning


def nav_cells(link, valid=True, **kw):
  c = cells(**kw)
  c.navValid, c.navLinkClass = valid, link
  return c


def test_stock_highway_helper():
  assert side_cells_on_stock_highway(SimpleNamespace(sideCells=nav_cells(1)))
  for c in (nav_cells(0), nav_cells(2), nav_cells(5), nav_cells(7), nav_cells(1, valid=False), cells()):
    assert not side_cells_on_stock_highway(SimpleNamespace(sideCells=c))
  assert not side_cells_on_stock_highway(SimpleNamespace(vEgo=1.0))


@pytest.mark.parametrize("link", [0, 1, 2, 5])
@pytest.mark.parametrize("mode", [MODE_NUDGE, MODE_AUTO])
def test_rear_cell_blocks_on_every_road(link, mode):
  # general roads with the highway copy (the stock HDA icon on): a car in the rear cell blocks like on a highway (the
  # safe side); only the lane change speed raise needs the stock highway
  d = CellDrive(nav_cells(link, left=cell(True, 6.0)), mode=mode)
  d.blinker("left")
  if mode == MODE_NUDGE:
    d.cs.steeringPressed, d.cs.steeringTorque = True, 1.0
  d.seconds(3.0)
  assert d.dh.lane_change_state == LCS.preLaneChange and d.alc.rear_cell_occupied(LCD.left)


def test_rear_cell_off_the_highway_without_copy_changes_nothing():
  # a general road without the copy: the stock HDA is off, the cells are empty and not trusted, nothing changes
  d = CellDrive(nav_cells(0, hda=0))
  d.blinker("left")
  d.seconds(1.1)
  assert d.dh.lane_change_state == LCS.laneChangeStarting
