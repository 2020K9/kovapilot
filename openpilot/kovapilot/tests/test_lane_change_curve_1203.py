"""kova_lcfix_1203 curve lane change A (janpoo 12/03 09:27 "진행해줘", 09:35 확정).

Before crossing, in a curve (ASSIST_ROAD_RADIUS), a bounded curvature toward the target lane centre is added where the model
steers less that way (drive 000007cf segment 26, 07:47:11: 0.43 m toward the line in 3 s in a 153-226 m curve). Straight
roads get nothing; a blocking side source, the driver steering the other way or a cancel take it out.

KOVA: 커브에서 선 넘기 전에만 목표 차로 가운데 쪽 보탬 곡률. 직선은 0, 막힘·반대 조향·취소면 뺌.
"""
from pathlib import Path
from types import SimpleNamespace

import numpy as np
import pytest

from openpilot.common.realtime import DT_MDL
from openpilot.kovapilot.lateral import auto_lane_change as alc_mod
from openpilot.kovapilot.lateral.auto_lane_change import (ASSIST_LAT_ACCEL_MAX, ASSIST_RATE_DEG_S, ASSIST_ROAD_RADIUS,
                                                         curvature_per_degree, lane_change_assist)
from openpilot.kovapilot.tests.test_auto_lane_change import LANE_WIDTH, LCD, LCS, Drive, drive_into_change

OP = Path(__file__).resolve().parents[2]
X = np.linspace(0.0, 100.0, 33)


# ***** curve A *****

def curved_model(offset=0.0, k=0.0, curvature=0.0, width=LANE_WIDTH):
  """modelV2-like lanes in a road of curvature k (1/m, right positive) and the model curvature."""
  bend = k * X ** 2 / 2.0
  ys = [(-1.5 * width - offset), (-0.5 * width - offset), (0.5 * width - offset), (1.5 * width - offset)]
  lanes = [SimpleNamespace(x=X, y=y + bend) for y in ys]
  edges = [SimpleNamespace(x=X, y=ys[0] - 0.5 + bend), SimpleNamespace(x=X, y=ys[3] + 0.5 + bend)]
  return SimpleNamespace(laneLines=lanes, laneLineProbs=[0.9] * 4, roadEdges=edges,
                         action=SimpleNamespace(desiredCurvature=curvature))


def test_assist_constants():
  assert ASSIST_ROAD_RADIUS == 400.0 and ASSIST_LAT_ACCEL_MAX == 0.5 and ASSIST_RATE_DEG_S == 5.0


def test_assist_none_on_a_straight_road():
  for curvature in (0.0, 0.002, -0.002):
    assert lane_change_assist(curved_model(k=0.0, curvature=curvature), LCD.right, 14.7, curvature) == 0.0
  k = 0.99 / ASSIST_ROAD_RADIUS
  assert lane_change_assist(curved_model(k=k, curvature=k), LCD.right, 14.7, k) == 0.0


def test_assist_in_the_segment_26_curve():
  # 000007cf segment 26: 53 km/h, right lane change in a ~200 m right curve, the model following the curve
  v, k = 14.7, 1.0 / 200.0
  m = curved_model(offset=0.0, k=k, curvature=k)
  add = lane_change_assist(m, LCD.right, v, k)
  assert 0.0 < add <= ASSIST_LAT_ACCEL_MAX / v ** 2 + 1e-12  # toward the right (target) lane, at most ASSIST_LAT_ACCEL_MAX
  # with the car still at the start the full limit
  assert lane_change_assist(curved_model(offset=-1.5, k=k, curvature=k), LCD.right, v, k) == pytest.approx(ASSIST_LAT_ACCEL_MAX / v ** 2)
  # the model already steering that way enough: nothing
  assert lane_change_assist(m, LCD.right, v, k + 0.01) == 0.0
  # never against the model: a left lane change gets a left (negative) curvature only
  assert lane_change_assist(curved_model(k=k, curvature=k), LCD.left, v, k) < 0.0
  assert lane_change_assist(curved_model(k=-k, curvature=-k), LCD.left, v, -k) < 0.0


def test_assist_ramps_and_stops(monkeypatch):
  v, k = 14.7, 1.0 / 200.0
  d = Drive()
  d.cs.vEgo = v
  drive_into_change(d, "right")
  d.offset = 0.3
  step = ASSIST_RATE_DEG_S * DT_MDL * curvature_per_degree(d.alc.vm, v)
  m = curved_model(offset=d.offset, k=k, curvature=k)
  outs = [d.alc.assist_curvature(m, v, d.dh.lane_change_state) for _ in range(40)]
  assert outs[0] == pytest.approx(step)
  assert all(b - a <= step + 1e-12 for a, b in zip(outs, outs[1:], strict=False))
  assert outs[-1] == pytest.approx(lane_change_assist(m, LCD.right, v, k))
  # a blind-spot warning (the driver pushing: no cancel) takes it out, ramped
  d.cs.rightBlindspot = True
  d.cs.steeringPressed, d.cs.steeringTorque = True, -400.0  # the driver steers into it: driver_pushes, no cancel
  d.step()
  assert d.dh.lane_change_state == LCS.laneChangeStarting
  out = d.alc.assist_curvature(m, v, d.dh.lane_change_state)
  assert out == pytest.approx(outs[-1] - step)
  d.cs.rightBlindspot = False
  d.cs.steeringPressed, d.cs.steeringTorque = False, 0.0
  # after the crossing it ramps out
  d.alc.crossed = True
  outs = [d.alc.assist_curvature(m, v, d.dh.lane_change_state) for _ in range(40)]
  assert outs[-1] == 0.0 and all(b <= a for a, b in zip(outs, outs[1:], strict=False))


def test_assist_zero_when_returning_or_off():
  v, k = 14.7, 1.0 / 200.0
  d = Drive()
  d.cs.vEgo = v
  m = curved_model(k=k, curvature=k)
  assert d.alc.assist_curvature(m, v, LCS.off) == 0.0  # no lane change
  drive_into_change(d, "right")
  for _ in range(10):
    d.alc.assist_curvature(m, v, d.dh.lane_change_state)
  assert d.alc.assist_out > 0.0
  d.cs.brakePressed = True  # cancels an automatic lane change: the return takes over
  d.step()
  assert d.alc.returning and d.alc.assist_out == 0.0
  assert d.alc.assist_curvature(m, v, d.dh.lane_change_state) == 0.0


def test_assist_straight_lane_change_untouched():
  d = Drive()
  drive_into_change(d, "left")
  m = curved_model(offset=-0.3, k=0.0, curvature=-0.002)
  assert all(d.alc.assist_curvature(m, 25.0, d.dh.lane_change_state) == 0.0 for _ in range(20))


def test_modeld_adds_it_before_the_return():
  # kova_up10_1215 5부: modeld calls its lane change parts in kovapilot/addon/modeld.py
  src = (OP / "selfdrive/modeld/modeld.py").read_text() + (OP / "kovapilot/addon/modeld.py").read_text()
  a = src.index("assist = ALC.assist_curvature(modelv2_send.modelV2, v_ego, DH.lane_change_state)")
  c = src.index("centering = LCN.update_modeld(")
  r = src.index("return_curvature = ALC.return_curvature(modelv2_send.modelV2, v_ego, last_curvature)")
  assert c < a < r
  assert alc_mod.ASSIST_LOOKAHEAD_S == 4.0
