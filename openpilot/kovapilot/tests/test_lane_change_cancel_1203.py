"""kova_lcfix_1203 lane change cancel B (janpoo 12/03 09:27 "진행해줘", 09:35 확정).

An oncoming radar object (drive 000007cf segment 28), a jumping rear cell distance (segment 49) and a short or light
opposite torque (segment 59) no longer cancel a lane change in progress; the crossing (CROSSED_PAST) and the real side and
rear car cancels stay.

KOVA: 잘못 걸리던 취소 셋(맞은편 물체·뒤 칸 첫 값 뜀·짧은/약한 반대 토크)만 고침. 넘음 판정·진짜 옆차·뒷차 취소 그대로.
"""
import pytest

from openpilot.common.realtime import DT_MDL
from openpilot.kovapilot.lateral.auto_lane_change import (CROSSED_PAST, OPPOSITE_STEER_TIME, OPPOSITE_STEER_TORQUE, RADAR_ONCOMING_SPEED,
                                                         RADAR_STATIONARY_SPEED, REAR_CELL_HOLD_FRAMES, REAR_CELL_JUMP,
                                                         REAR_CELL_RATE_FRAMES, radar_object_blocks, radar_object_oncoming)
from openpilot.kovapilot.tests.test_auto_lane_change import LCD, LCS, Drive, drive_into_change, model
from openpilot.kovapilot.tests.test_radar_lane_change import RIGHT_LANE_Y, RadarDrive, point
from openpilot.kovapilot.tests.test_rear_cell_lane_change import cell, cells, run_source


# ***** cancel B: radar *****

def test_oncoming_constant():
  assert RADAR_ONCOMING_SPEED == RADAR_STATIONARY_SPEED == 2.0


@pytest.mark.parametrize("d_rel,v_rel,v_ego,blocks", [
  (93.0, -31.8, 13.9, False),  # drive 000007cf segment 28: -18 m/s over the ground, 93 m ahead
  (40.0, -25.0, 13.9, False),  # oncoming, -11 m/s
  (2.0, -31.8, 13.9, True),    # still blocks beside the car
  (20.0, -9.0, 25.0, True),    # the same direction, closing: blocks as before
  (60.0, -20.0, 25.0, True),   # 5 m/s over the ground the same way, reaches 3 m in 3 s: blocks as before
  (10.0, -24.5, 25.0, False),  # standing still (0.5 m/s): near only, as before
])
def test_radar_oncoming(d_rel, v_rel, v_ego, blocks):
  assert radar_object_blocks(d_rel, v_rel, v_ego) == blocks


def test_oncoming_boundary():
  assert radar_object_oncoming(-15.0, 12.9)
  assert not radar_object_oncoming(-14.9, 12.9)
  assert radar_object_blocks(20.0, -14.9, 12.9)  # -2.0 m/s over the ground: neither standing still nor oncoming, closing
  assert not radar_object_blocks(20.0, -15.5, 12.9)


def test_oncoming_object_does_not_cancel_but_a_closing_car_does():
  for v_rel, cancels in ((-31.8 - 25.0 + 13.9, False), (-10.0, True)):
    d = RadarDrive()
    d.blinker("right")
    d.seconds(1.1)
    assert d.dh.lane_change_state == LCS.laneChangeStarting
    d.lane_change_prob = 0.9
    d.offset = 0.4
    d.points = [point(1501, 30.0, RIGHT_LANE_Y, v_rel)]
    d.seconds(0.5)
    assert (d.dh.lane_change_state == LCS.off and d.alc.returning) == cancels


# ***** cancel B: rear cells *****

def test_rear_jump_constant():
  assert REAR_CELL_JUMP == 2.0
  assert REAR_CELL_JUMP / DT_MDL == pytest.approx(40.0)


def test_rear_first_value_jump_ignored():
  # drive 000007cf segment 49: 25.0 m (the end) for 1 s, then 20.1 m and falling back to 21.2 m
  frames = [cells(left=cell(True, 25.0))] * 20 + [cells(left=cell(True, 20.1 + 0.05 * i)) for i in range(24)]
  _, out = run_source(frames)
  assert not any(o[1] for o in out)


def test_rear_jump_then_really_closing_blocks():
  # the same jump, then a car really closing at 10 m/s: blocks once REAR_CELL_RATE_FRAMES readings agree
  frames = [cells(left=cell(True, 25.0))] * 20 + [cells(left=cell(True, 20.1 - 0.5 * i)) for i in range(20)]
  _, out = run_source(frames)
  first = next(i for i, o in enumerate(out) if o[1])
  assert first == 20 + REAR_CELL_RATE_FRAMES + REAR_CELL_HOLD_FRAMES - 1


def test_rear_jump_into_near_blocks_at_once():
  frames = [cells(left=cell(True, 25.0))] * 20 + [cells(left=cell(True, 6.0))] * 5
  _, out = run_source(frames)
  assert [o[1] for o in out[20:]] == [False, False, True, True, True]


def test_rear_steady_closing_unchanged():
  frames = [cells(right=cell(True, 15.0 - 0.3 * i)) for i in range(20)]  # 6 m/s, steps of 0.3 m
  _, out = run_source(frames)
  assert next(i for i, o in enumerate(out) if o[2]) == REAR_CELL_RATE_FRAMES + REAR_CELL_HOLD_FRAMES - 1


# ***** cancel B: opposite torque *****

def test_opposite_constants():
  assert OPPOSITE_STEER_TORQUE == 300 and OPPOSITE_STEER_TIME == 0.5
  assert CROSSED_PAST == 0.3  # the crossing is not changed


def _into_right(d):
  drive_into_change(d, "right")
  d.offset = 0.5
  d.step()


def test_short_opposite_torque_does_not_cancel():
  # drive 000007cf segment 59: steeringPressed with -264 to -373 for a moment at the end of the lane change
  d = Drive()
  _into_right(d)
  d.cs.steeringPressed, d.cs.steeringTorque = True, 373.0
  d.seconds(OPPOSITE_STEER_TIME - 2 * DT_MDL)
  d.cs.steeringTorque = 264.0  # below OPPOSITE_STEER_TORQUE: the count starts over
  d.step()
  d.cs.steeringTorque = 373.0
  d.seconds(OPPOSITE_STEER_TIME - 2 * DT_MDL)
  assert d.dh.lane_change_state == LCS.laneChangeStarting and not d.alc.returning


def test_light_opposite_torque_does_not_cancel():
  d = Drive()
  _into_right(d)
  d.cs.steeringPressed, d.cs.steeringTorque = True, OPPOSITE_STEER_TORQUE - 1.0
  d.seconds(2.0)
  assert d.dh.lane_change_state == LCS.laneChangeStarting and not d.alc.returning


def test_held_opposite_torque_cancels():
  d = Drive()
  _into_right(d)
  d.cs.steeringPressed, d.cs.steeringTorque = True, float(OPPOSITE_STEER_TORQUE)
  n = round(OPPOSITE_STEER_TIME / DT_MDL)
  d.step(n - 1)
  assert d.dh.lane_change_state == LCS.laneChangeStarting
  d.step()
  assert d.dh.lane_change_state == LCS.off and d.alc.returning
  d.cs.steeringPressed, d.cs.steeringTorque = False, 0.0  # released: the return steers (the driver steering back is followed)
  d.step(5)
  last = None
  for _ in range(10):
    last = d.alc.return_curvature(model(d.offset), d.cs.vEgo, last)
  assert last < 0  # back to the left


def test_opposite_before_start_still_blocks_the_automatic_start():
  d = Drive()
  d.blinker("right")
  d.cs.steeringPressed, d.cs.steeringTorque = True, 1.0  # any opposite steeringPressed, as before
  d.step()
  d.cs.steeringPressed, d.cs.steeringTorque = False, 0.0
  d.seconds(2.0)
  assert d.dh.lane_change_state == LCS.preLaneChange and d.alc.block_reason(LCD.right) == "cancelled"


def test_blindspot_still_cancels_at_once():
  d = Drive()
  _into_right(d)
  d.cs.rightBlindspot = True
  d.step()
  assert d.dh.lane_change_state == LCS.off and d.alc.returning
