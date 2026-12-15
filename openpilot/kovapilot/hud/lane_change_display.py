"""Cluster lane change display (hudControl.left/rightLaneChangeArrow, left/rightLaneChangeTarget; kova_lcdisplay_1205,
janpoo 12/05 15:52 '1. B, 이건 링크에도 전송 되도록', 16:13 '링크에도 그려줘').

While openpilot steers (carControl.latActive) the cluster shows the lane change the way carrot-wip and sunnypilot draw it:
- arrow: the side of the driver's turn signal (carState.leftBlinker / rightBlinker), both sides with the hazard lights;
- target lane: the lane the car changes into, green, only while the lane change has started (laneChangeStarting) and only on
  its side (laneChangeDirection). Waiting (preLaneChange, also while a lane change is blocked), laneChangeFinishing and off
  show no target lane, so a blocked lane change shows the arrow only.
Without openpilot steering all four are false (opendbc then keeps the camera's values; the IONIQ 9 camera sent 0 there in
every rlog while openpilot steered, kova_ccnchud2_1205).

The lane change state and direction are the ones controlsd lights CC.left/rightBlinker from (modelV2.meta). This is the only
place that decides the four fields: controlsd puts them into carControl.hudControl, opendbc (Hyundai CAN-FD CCNC_0x161
LCA_LEFT/RIGHT_ARROW 2, LANE_LEFT/RIGHT 1) and the KovaLink gateway (telemetry clusterLaneChange) use them as they are.
"""
from typing import NamedTuple

from openpilot.cereal import log

LaneChangeState = log.LaneChangeState
LaneChangeDirection = log.LaneChangeDirection


class LaneChangeDisplay(NamedTuple):
  left_arrow: bool
  right_arrow: bool
  left_target: bool
  right_target: bool


NO_DISPLAY = LaneChangeDisplay(False, False, False, False)


def lane_change_display(lat_active, left_blinker, right_blinker, lane_change_state, lane_change_direction) -> LaneChangeDisplay:
  """The four hudControl fields from carControl.latActive, carState.left/rightBlinker and modelV2.meta laneChangeState /
  laneChangeDirection."""
  if not lat_active:
    return NO_DISPLAY
  starting = lane_change_state == LaneChangeState.laneChangeStarting
  return LaneChangeDisplay(bool(left_blinker), bool(right_blinker),
                           bool(starting and lane_change_direction == LaneChangeDirection.left),
                           bool(starting and lane_change_direction == LaneChangeDirection.right))
