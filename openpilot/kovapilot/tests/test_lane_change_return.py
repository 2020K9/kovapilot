"""KOVA lane change, 2026-11-30 (janpoo #kovapilot-core 21:13 1A / 2A, 21:19 'B only when the car behind is far too fast'):
one lane per turn signal, the smooth return to the original lane and its urgent row, a turn signal going off after more
than half never cancels, the return follows the original lane through the model relabelling its lines.

KOVA 2026-11-30: 깜빡이 한 번에 한 차선, 취소 복귀 2초·핸들 1초 10도(뒤차가 아주 빠르면 1초·20도), 반 넘은 뒤 깜빡이 꺼져도
마저 넘어감, 모델이 차선 번호를 바꿔도 원래 차선으로 돌아감(000007ba 25구간 1540초 흔들림)."""
from types import SimpleNamespace

import numpy as np
import pytest

from openpilot.common.realtime import DT_MDL
from openpilot.kovapilot.lateral import auto_lane_change as alc_mod
from openpilot.kovapilot.lateral.auto_lane_change import (CROSSED_PAST, MODE_AUTO, MODE_NUDGE, RETURN_PROFILES, RETURN_URGENT_CLOSING,
                                                         RETURN_URGENT_TIME, AutoLaneChange, ReturnPath, curvature_per_degree,
                                                         rear_cell_fast, return_curvature)
from openpilot.kovapilot.tests.test_auto_lane_change import LANE_WIDTH, LCD, LCS, X, Drive, car_params, drive_into_change
from openpilot.kovapilot.tests.test_rear_cell_lane_change import cell, cells
from openpilot.selfdrive.controls.lib.desire_helper import DesireHelper


def ioniq9_vm():
  from opendbc.car.hyundai.interface import CarInterface
  from opendbc.car.vehicle_model import VehicleModel
  return VehicleModel(CarInterface.get_non_essential_params("HYUNDAI_IONIQ_9"))


def finish(d):
  """The model has finished the lane change (DesireHelper: probability below 0.02 after 0.5 s)."""
  d.lane_change_prob = 0.0
  d.seconds(0.6)


# ---- 가. one lane per turn signal

def test_profiles_and_constants():
  assert RETURN_PROFILES["normal"].time_s == 2.0 and RETURN_PROFILES["normal"].rate_deg_s == 10.0
  assert RETURN_PROFILES["urgent"].time_s == 1.0 and RETURN_PROFILES["urgent"].rate_deg_s == 20.0
  assert RETURN_URGENT_CLOSING == pytest.approx(30 / 3.6) and RETURN_URGENT_TIME == 3.0
  assert alc_mod.RETURN_MAX_LAT_ACCEL == 2.0 and CROSSED_PAST == 0.3


def test_held_signal_keeps_the_new_lane():
  # 2026-11-30 drive 000007ba segment 11: the stalk held 29 s, after the first lane change openpilot waited for the next one
  d = Drive()
  drive_into_change(d)
  finish(d)
  assert d.dh.lane_change_state == LCS.off and d.dh.desire == 0
  d.states = []
  d.seconds(10.0)  # signal still on, side lane clear
  assert all(s[0] == LCS.off for s in d.states)
  d.cs.steeringPressed, d.cs.steeringTorque = True, 1.0  # a nudge does not start the next one either
  d.seconds(1.0)
  assert all(s[0] == LCS.off for s in d.states)
  d.cs.steeringPressed, d.cs.steeringTorque = False, 0.0
  # signal off and on again: the next lane change
  d.blinker(None)
  d.step(2)
  d.blinker("left")
  d.seconds(1.1)
  assert d.dh.lane_change_state == LCS.laneChangeStarting


def test_held_signal_nudge_mode():
  d = Drive(mode=MODE_NUDGE)
  d.blinker("right")
  d.seconds(0.5)
  d.cs.steeringPressed, d.cs.steeringTorque = True, -1.0
  d.step()
  assert d.dh.lane_change_state == LCS.laneChangeStarting
  d.cs.steeringPressed, d.cs.steeringTorque = False, 0.0
  d.lane_change_prob = 0.9
  d.step(3)
  finish(d)
  assert d.dh.lane_change_state == LCS.off
  d.cs.steeringPressed, d.cs.steeringTorque = True, -1.0
  d.seconds(1.0)
  assert d.dh.lane_change_state == LCS.off
  d.blinker(None)
  d.step(2)
  d.blinker("right")
  d.step()
  assert d.dh.lane_change_state in (LCS.preLaneChange, LCS.laneChangeStarting)
  d.step()
  assert d.dh.lane_change_state == LCS.laneChangeStarting


def test_stock_desire_helper_one_lane_per_signal():
  # cars without KOVA AutoLaneChange (alc None) the same way
  dh = DesireHelper()
  cs = SimpleNamespace(vEgo=25.0, leftBlinker=True, rightBlinker=False, steeringPressed=True, steeringTorque=1.0,
                       leftBlindspot=False, rightBlindspot=False)
  states = []
  for i in range(int(12.0 / DT_MDL)):
    dh.update(cs, True, 0.9 if i < 40 else 0.0)
    states.append(dh.lane_change_state)
  assert states.count(LCS.laneChangeStarting) > 0 and states[-1] == LCS.off
  first_end = states.index(LCS.off, states.index(LCS.laneChangeStarting))
  assert all(s == LCS.off for s in states[first_end:])


def test_one_touch_signal_still_finishes():
  # one-touch: the lamp goes off during the lane change; the lane change carries on, as before
  d = Drive()
  drive_into_change(d, "right")
  d.offset = 0.4
  d.step()
  d.blinker(None)
  d.seconds(1.0)
  assert d.dh.lane_change_state == LCS.laneChangeStarting and not d.alc.returning
  finish(d)
  assert d.dh.lane_change_state == LCS.off and not d.alc.returning


# ---- 다. more than half: a signal going off (or a side car) does not cancel

def test_past_half_counts_as_crossed():
  d = Drive()
  drive_into_change(d, "right")
  d.offset = 0.5 * LANE_WIDTH + CROSSED_PAST - 0.05  # the line 0.25 m left of the car centre
  d.step()
  assert not d.alc.crossed
  d.offset = 0.5 * LANE_WIDTH + CROSSED_PAST + 0.05
  d.step()
  assert d.alc.crossed
  d.blinker(None)  # the signal goes off
  d.cs.rightBlindspot = True  # and a car comes up on the target side
  d.seconds(1.0)
  assert d.dh.lane_change_state == LCS.laneChangeStarting and not d.alc.returning
  finish(d)
  assert d.dh.lane_change_state == LCS.off and not d.alc.returning


# ---- 나·라. the return

def lanes(y, heading, width=LANE_WIDTH):
  """modelV2-like lanes from a car y m right of the original lane centre, heading rad to the right: the model's current
  lane is the lane the car centre is in (the model relabels when the car centre crosses a line)."""
  shift = int(np.floor(y / width + 0.5))
  yc = y - shift * width
  ys = [-1.5 * width - yc, -0.5 * width - yc, 0.5 * width - yc, 1.5 * width - yc]
  lines = [SimpleNamespace(x=X, y=v - heading * X) for v in ys]
  return SimpleNamespace(laneLines=lines, laneLineProbs=[0.9] * 4, roadEdges=[lines[0], lines[3]])


def run_return(v, y0, heading0, curvature0, width=LANE_WIDTH, rear=None, seconds=10.0, lag=0.15):
  """A right lane change cancelled with the car y0 m right of the original lane centre. Kinematics in the modelV2 frame,
  the car curvature following the command with a first-order lag. rear(t) -> right rear cell distance or None."""
  vm = ioniq9_vm()
  alc = AutoLaneChange(car_params(radar=False), mode=MODE_AUTO)
  alc.vm = vm
  cs = SimpleNamespace(vEgo=v, leftBlinker=False, rightBlinker=False, steeringPressed=False, steeringTorque=0.0,
                       leftBlindspot=False, rightBlindspot=False, blindspotFresh=True, brakePressed=False,
                       cruiseState=SimpleNamespace(available=True))
  cc = SimpleNamespace(enabled=True, latActive=True)
  dm = SimpleNamespace(disableReason=0, alertLevel=0)
  y, psi, k_act, last = y0, heading0, curvature0, curvature0
  out = []
  t = 0.0
  alc.started(LCD.right)
  if rear is not None:  # the rear cells are read every frame, also before the cancel
    for j in range(alc_mod.REAR_CELL_RATE_FRAMES + alc_mod.REAR_CELL_HOLD_FRAMES):
      d = rear(-(alc_mod.REAR_CELL_RATE_FRAMES + alc_mod.REAR_CELL_HOLD_FRAMES - j) * DT_MDL)
      cs.sideCells = cells(right=cell(d is not None, d if d is not None else 25.0))
      alc.rear_cells.update(cs)
  for i in range(int(seconds / DT_MDL)):
    if rear is not None:
      d = rear(t)
      cs.sideCells = cells(right=cell(d is not None, d if d is not None else 25.0))
    m = lanes(y, psi, width)
    sm = {"carState": cs, "carControl": cc, "driverMonitoringState": dm, "kovaDriverMonitoring": dm, "controlsState": SimpleNamespace(curvature=k_act)}
    alc.update(sm, m, LCS.laneChangeStarting if i == 0 else LCS.off, 0.0)
    if i == 0:
      alc.begin_return()
    if not alc.returning:
      break
    k = alc.return_curvature(m, v, last)
    out.append((t, y, psi, k, k / curvature_per_degree(vm, v), alc.return_urgent))
    last = k
    for _ in range(5):
      k_act += (k - k_act) * (DT_MDL / 5) / lag
      psi += k_act * v * DT_MDL / 5
      y += v * np.sin(psi) * DT_MDL / 5
    t += DT_MDL
  return out, alc


def angle_rates(out):
  return [abs(b[4] - a[4]) / DT_MDL for a, b in zip(out, out[1:], strict=False)]


def settle_time(out, within=0.3):
  for i, row in enumerate(out):
    if all(abs(r[1]) < within for r in out[i:]):
      return row[0]
  return None


@pytest.mark.parametrize("kph", [50, 80, 100])
@pytest.mark.parametrize("y0", [0.6, 1.2])
def test_return_angle_rate_and_time(kph, y0):
  v = kph / 3.6
  out, alc = run_return(v, y0, 0.02, 0.0005)
  assert max(angle_rates(out)) <= RETURN_PROFILES["normal"].rate_deg_s + 1e-6
  assert max(abs(r[3]) for r in out) * v ** 2 <= RETURN_PROFILES["normal"].lat_accel + 1e-6
  t = settle_time(out)
  assert t is not None and t < 6.0
  assert not alc.returning  # ended in the original lane
  assert abs(out[-1][1]) < alc_mod.RETURN_DONE_OFFSET
  # never further out than the line it was crossing plus the drift of the heading at the cancel
  assert max(r[1] for r in out) < 0.5 * LANE_WIDTH + 0.6


def test_scene_000007ba_25_follows_the_original_lane_past_the_line():
  # 2026-11-30 drive 000007ba segment 25, 1540.35 s: 51 km/h, 2.65 m lanes, the car 0.16 m left of the line it was
  # crossing, still heading right. It crosses the line after the cancel; the model then calls the target lane current.
  v, width = 14.1, 2.65
  out, alc = run_return(v, 0.5 * width - 0.16, 0.03, 0.0005, width=width)
  crossed = [r for r in out if r[1] > 0.5 * width]
  assert crossed, "the scene drives past the line"
  # until the car is back on the original side of the line the return never steers further right than at the cancel
  back = next(i for i, r in enumerate(out) if r[1] < 0.5 * width and i > out.index(crossed[-1]))
  assert all(r[3] <= 0.0005 + 1e-4 for r in out[:back])
  assert max(angle_rates(out)) <= RETURN_PROFILES["normal"].rate_deg_s + 1e-6
  assert not alc.returning and abs(out[-1][1]) < alc_mod.RETURN_DONE_OFFSET
  # the old return (pure pursuit to the model's current lane) steered right there
  y, psi = crossed[0][1], crossed[0][2]
  assert return_curvature(lanes(y, psi, width), v) > 0.0


def test_return_path_matches_the_relabelled_lane():
  path = ReturnPath.start(lanes(1.0, 0.0))
  assert path.e == pytest.approx(-1.0, abs=1e-6) and path.pair == (1, 2)
  path.update(lanes(2.0, 0.0), 10.0, 0.0)  # 1.0 m farther: no lane within the gate, predicted
  assert path.pair is None
  path.e = -2.0
  path.update(lanes(2.0, 0.0), 10.0, 0.0)  # past the line (1.8 m): the original lane is the model's left lane now
  assert path.pair == (0, 1) and path.e == pytest.approx(-2.0, abs=1e-6)


def rear_closing(start, closing):
  return lambda t: min(max(start - closing * t, 0.0), 25.0)  # the rear cell distance ends at 25 m


@pytest.mark.parametrize("start,closing,urgent", [
  (25.0, 9.0, True),    # 32 km/h faster
  (14.0, 5.0, True),    # reaches the car in 2.8 s
  (20.0, 5.0, False),   # 4 s
  (8.0, 0.0, False),    # beside, same speed
])
def test_rear_cell_fast(start, closing, urgent):
  d = [start - closing * DT_MDL * i for i in range(alc_mod.REAR_CELL_RATE_FRAMES + 1)]
  assert rear_cell_fast(d) == urgent
  assert not rear_cell_fast(d[:-1])  # before the closing speed is known


def test_urgent_return_with_a_fast_car_behind():
  v = 80 / 3.6
  normal, _ = run_return(v, 1.2, 0.02, 0.0005)
  urgent, alc = run_return(v, 1.2, 0.02, 0.0005, rear=rear_closing(20.0, 10.0))
  assert not normal[-1][5] and urgent[0][5]  # a car 36 km/h faster 20 m behind at the cancel
  assert max(angle_rates(urgent)) <= RETURN_PROFILES["urgent"].rate_deg_s + 1e-6
  assert max(angle_rates(urgent)) > RETURN_PROFILES["normal"].rate_deg_s
  assert settle_time(urgent) < settle_time(normal)


def test_urgent_starts_when_the_car_shows_up_during_the_return():
  v = 80 / 3.6
  out, _ = run_return(v, 1.2, 0.02, 0.0005, rear=lambda t: None if t < 0.5 else max(25.0 - 10.0 * (t - 0.5), 0.0))
  first = next(r for r in out if r[5])
  assert first[0] >= 0.5 + (alc_mod.REAR_CELL_RATE_FRAMES + alc_mod.REAR_CELL_HOLD_FRAMES - 1) * DT_MDL - 1e-6
  assert all(r[5] for r in out[out.index(first):])  # stays urgent for the rest of the return


def test_slow_car_behind_keeps_the_normal_return():
  v = 80 / 3.6
  out, _ = run_return(v, 1.2, 0.02, 0.0005, rear=rear_closing(20.0, 1.0))
  assert not any(r[5] for r in out)


def test_untrusted_rear_cells_never_urgent():
  v = 80 / 3.6
  vm = ioniq9_vm()
  out, alc = run_return(v, 1.2, 0.02, 0.0005)
  assert curvature_per_degree(vm, v) > 0.0 and not any(r[5] for r in out)


def test_driver_steering_back_is_followed_not_held():
  # 000007ba segment 25: the driver pushed left (towards the original lane) during the return; the return follows the car
  d = Drive()
  drive_into_change(d)  # left
  d.offset = -0.8
  d.step()
  d.cs.leftBlindspot = True
  d.step()
  assert d.alc.returning
  d.cs.steeringPressed, d.cs.steeringTorque = True, -1.0  # right, back towards the original lane
  d.step()
  assert d.alc.returning
  assert d.alc.return_curvature(lanes(-0.8, 0.0), d.cs.vEgo, last=0.001) == pytest.approx(0.001)  # no car curvature: holds
  d.alc.car_curvature = 0.002
  assert d.alc.return_curvature(lanes(-0.8, 0.0), d.cs.vEgo, last=0.0019) == pytest.approx(0.002)
  assert d.alc.plan is None  # planned again once the driver lets go
  d.cs.steeringPressed, d.cs.steeringTorque = False, 0.0
  d.step(5)
  assert d.alc.returning and d.alc.return_curvature(lanes(-0.8, 0.0), d.cs.vEgo, last=0.002) is not None
  assert d.alc.plan is not None


def test_without_last_curvature_no_rate_limit():
  # the old API (tests, replays): return_curvature(model, v_ego) has no rate limit, the pursuit target only
  d = Drive()
  drive_into_change(d)
  d.offset = -0.8
  d.step()
  d.cs.leftBlindspot = True
  d.step()
  assert d.alc.returning
  k = d.alc.return_curvature(lanes(-0.8, 0.0), d.cs.vEgo)
  assert k is not None and k > 0.0
  step = RETURN_PROFILES["normal"].rate_deg_s * DT_MDL * curvature_per_degree(d.alc.vm, d.cs.vEgo)
  assert d.alc.return_curvature(lanes(-0.8, 0.0), d.cs.vEgo, last=-0.01) == pytest.approx(-0.01 + step)
