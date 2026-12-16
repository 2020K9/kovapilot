"""KOVA kova_bsmlcstart2_1205 (janpoo 2026-12-05 08:36 '계획대로 수정해보자': the start block only, 3 of kova_bsmlcfix_1204).
janpoo 08:04: slow to a fitting speed only for a car in the side lane ahead, to go in behind it, and with a car detected
behind on that side wait and change lanes after it — so 4 of the earlier job kova_bsmlcstart_1205 (no slowing while waiting
with a car behind) is not in this change and the lane change speed is as before. Drive 000007d5 segment 74 (19:24:00): the
automatic lane change started 1.95 s after the warning went off with the car that had been in the blind spot 20 m behind in
the rear cell, and the warning came back 1.5 s later; a car 13-17 m ahead in the left lane at 72-73 km/h, and the car had
slowed at -1.0 m/s^2 (68.2 -> 61.8 km/h) to go in behind it.

  3 a start, automatic or by the nudge, needs the warning off 3 s (was 2 s; also without radar data) and, with trusted rear
    cells, no car within 25 m behind on that side (held 0.15 s, kept 1 s after; 25.0 is the end of the cell); it does not
    cancel a lane change in progress; untrusted cells change no decision
  g the lane change speed while waiting as before: with a car in the side lane ahead it slows to go in behind it also with a
    car within 25 m behind or within 3 s of the warning, and on through the longer wait of 3; without a car ahead in the
    side lane it does not slow (the speed code before the change reads neither the warning nor a rear car that does not
    close in, so the same scene without them gives the values before the change)
  a after a blind-spot cancel the return curvature is the value of the function before the change (5a2b68c36, copied below)
    on the same state, on the row it chose then (normal; urgent only for a car from behind far too fast), the hand toward the
    original lane followed and the hand toward the new lane winning as before
  b after a blind-spot cancel the same turn signal starts no lane change again (as before)
  c after a blind-spot cancel no acceleration (as before)
  f kova_crossblinker_1204: a turn signal that took the car into the next lane by hand while waiting starts no automatic
    lane change (as before)
  and the rest as before (other cancels, lateral control off, after crossing, a normal lane change, one per signal, no lane
  change).

Taken from the earlier job's test_blindspot_lane_change_start_1205.py (3bd83c5bf): all but the two tests of 4
(test_waiting_with_a_car_behind_does_not_slow, test_waiting_after_the_warning_does_not_slow_for_3_s: they pinned the slowing
left out while waiting); (g) is that scene the other way round. Tests of 2 (the urgent row), 5 (the boost), 6 (the restart),
3 A, the merge with kova_blinkerresume_1204 and the hand during the return are not here, as before.
The values are written out here (not imported) so this file also runs against the code before the change.
KOVA: 후측방 경고 때 차선 변경 — 시작 차단만(경고 꺼진 뒤 3초·뒤칸 25m 기다림). 차선 변경 속도(측전방 차가 있을 때만 그 차 뒤로
들어갈 감속, 기다림이 길어진 동안에도)·취소 뒤 복귀·다시 시작·가속과 조향은 바꾸기 전과 같음.
"""
import copy
from types import SimpleNamespace

import numpy as np
import pytest

from opendbc.car.structs import car
from openpilot.kovapilot.tests.model_leads import no_model_leads  # kova_up10_1215 4부: comma 1.0 leadsV3 (model sees no lead)
from openpilot.cereal import custom, log
from openpilot.common.realtime import DT_MDL
from openpilot.kovapilot.lateral.auto_lane_change import (MODE_AUTO, MODE_NUDGE, RETURN_FEEDBACK_KD, RETURN_FEEDBACK_KP,
                                                         AutoLaneChange, AutoState, LaneChangeDirection, ReturnPath,
                                                         ReturnPlan, curvature_per_degree)
from openpilot.kovapilot.longitudinal.lane_change_speed import LaneChangeSpeed
from openpilot.kovapilot.tests.test_auto_lane_change import LCD, LCS, Drive, car_params, drive_into_change
from openpilot.kovapilot.tests.test_lane_change_return import ioniq9_vm, lanes
from openpilot.kovapilot.tests.test_lane_change_speed import KPH, LANE_Y, LINE_X, LINES, NS, STANDARD, make_cp
from openpilot.kovapilot.tests.test_rear_cell_lane_change import cell, cells
from openpilot.selfdrive.controls.lib.longcontrol import LongCtrlState
from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner

BSM_CLEAR_S = 3.0  # 3
REAR_FAR_M = 25.0  # 3
KEEP_S = 1.0  # REAR_CELL_KEEP_TIME (unchanged)
LANE_W = 3.6
BACK = -300.0  # driver torque to the right: back toward the original lane after a left lane change
INTO = 300.0  # to the left: toward the cancelled side (the new lane)


def bsm_cancel(d, side="left", offset=0.8):
  """An automatic lane change to that side cancelled before crossing by the blind-spot warning (offset m that way)."""
  drive_into_change(d, side)
  d.offset = -offset if side == "left" else offset
  d.step()
  if side == "left":
    d.cs.leftBlindspot = True
  else:
    d.cs.rightBlindspot = True
  d.step()
  assert d.alc.returning and d.dh.lane_change_state == LCS.off


def back_in_lane(d):
  d.offset, d.lane_change_prob = 0.0, 0.0
  d.seconds(1.1)  # centred 1 s with the model done: the return ends
  assert not d.alc.returning


def step_return(d, n=1):
  """Drive steps with the return curvature asked every frame (as modeld does), the last one sent passed back."""
  for _ in range(n):
    d.step()
    d.last_k = d.alc.return_curvature(lanes(d.offset, 0.0), d.cs.vEgo, getattr(d, "last_k", None))


def move(d, to, step=0.1):
  """The car centre to `to` m right of the current lane centre in `step` m per model frame, the return curvature asked
  every frame."""
  while abs(to - d.offset) > 1e-9:
    d.offset = d.offset + float(np.clip(to - d.offset, -step, step))
    step_return(d)


# ---- as before: the cancels and the return

@pytest.mark.parametrize("cancel", ["opposite", "brake"])
def test_other_cancels_keep_the_row(cancel):
  # by the hand or the brake, no warning: the normal row as before (urgent only for a car from behind far too fast)
  d = Drive()
  drive_into_change(d)
  d.offset = -0.8
  d.step()
  if cancel == "opposite":
    d.cs.steeringPressed, d.cs.steeringTorque = True, -400.0
    d.seconds(0.6)
  else:
    d.cs.brakePressed = True
    d.step()
  assert d.alc.returning and not d.alc.return_urgent


def test_lateral_off_before_crossing_keeps_the_row():
  # lateral control off (DesireHelper.stopped) with the warning on: the return after it as before (normal row)
  d = Drive()
  drive_into_change(d)
  d.offset = -0.8
  d.step()
  d.cs.leftBlindspot = True
  d.cc.latActive = False
  d.step()
  assert d.alc.returning and not d.alc.return_urgent
  d.cc.latActive = True
  d.cs.leftBlindspot = False
  back_in_lane(d)
  d.seconds(4.0)  # no restart after a lateral pause ('used': this turn signal started one)
  assert all(s[0] != LCS.laneChangeStarting for s in d.states[-80:])


def test_driver_steering_to_the_new_lane_still_wins():
  d = Drive()
  bsm_cancel(d)
  d.cs.steeringPressed, d.cs.steeringTorque = True, INTO  # left, toward the cancelled side
  d.step()
  assert not d.alc.returning  # the return ends at once, as before


def test_near_the_centre_the_driver_steering_into_the_new_lane_still_wins():
  d = Drive()
  bsm_cancel(d)
  d.cs.steeringPressed, d.cs.steeringTorque = True, BACK
  move(d, -0.2)
  d.cs.steeringPressed, d.cs.steeringTorque = True, INTO
  d.step()
  assert not d.alc.returning  # at once, as before


# ---- a. the return after a blind-spot cancel: the function before the change

def _base_return_curvature(self, model, v_ego: float, last: float | None = None) -> float | None:
  """AutoLaneChange.return_curvature of 5a2b68c36 (before this change), the body copied unchanged."""
  if not self.returning:
    return None
  if self.path is None:
    self.path = ReturnPath.start(model)
    if self.path is None:
      return None
  profile = self.return_profile()
  per_degree = curvature_per_degree(self.vm, v_ego)
  v2 = max(v_ego, 1.0) ** 2
  y, yd = -self.path.e, v_ego * self.path.psi  # the car right of the original lane centre, and its lateral speed
  base = last if last is not None and np.isfinite(last) else (self.car_curvature if self.car_curvature is not None else 0.0)
  # the driver steers back towards the original lane: openpilot follows the car and does not hold it back (2026-11-30
  # drive 000007ba segment 25: the driver pushed left at 160-600 while returning); a new plan from where the driver
  # leaves the car
  back = LaneChangeDirection.left if self.return_dir == LaneChangeDirection.right else LaneChangeDirection.right
  if self.return_dir != LaneChangeDirection.none and self.driver_pushes(back):
    self.plan = None
    curvature = self.car_curvature if self.car_curvature is not None else base
  else:
    if self.plan is None or self.plan_urgent != self.return_urgent:
      self.plan = ReturnPlan(y, yd, v2 * (base - self.path.curvature), v_ego, profile, per_degree)
      self.plan_urgent, self.plan_frame = self.return_urgent, self.return_frames
    # the plan one frame ahead: the curvature sent now acts over the coming frame
    y_ref, yd_ref, ydd_ref = self.plan.at((self.return_frames - self.plan_frame + 1) * DT_MDL)
    accel = ydd_ref - RETURN_FEEDBACK_KP * (y - y_ref) - RETURN_FEEDBACK_KD * (yd - yd_ref)
    curvature = self.path.curvature + float(np.clip(accel, -profile.lat_accel, profile.lat_accel)) / v2
  if last is not None and np.isfinite(last):
    step = profile.rate_deg_s * DT_MDL * per_degree
    curvature = float(np.clip(curvature, last - step, last + step))
  self.return_out = curvature
  return curvature


def shadow(alc):
  """A copy of the return state for the function before the change (it sets plan, plan_urgent, plan_frame, return_out)."""
  s = copy.copy(alc)
  s.path, s.plan = copy.deepcopy(alc.path), copy.deepcopy(alc.plan)
  return s


def closed(v, y0, yd0, k0, hand, seconds, rear_fast=False, hand_deg=0.5, lag=0.08):
  """A left automatic lane change cancelled by the left warning, y0 m right of the original lane centre (negative = left),
  lateral speed yd0 m/s, the car curvature k0, an IONIQ 9 angle car: the car curvature follows the command with a
  first-order lag plus hand_deg wheel degrees toward the hand while it is on. hand(t) -> driver torque (0 off, BACK or
  INTO). rear_fast: a car in the trusted left rear cell closing at 10 m/s (far too fast: the urgent row as before). Every
  frame the command is also asked of the function before the change on the same state. Returns rows (t, y, command,
  command before, torque, plan_urgent) and the frame the return ended (None if it did not)."""
  vm = ioniq9_vm()
  alc = AutoLaneChange(car_params(radar=False), mode=MODE_AUTO)
  alc.vm = vm
  cs = SimpleNamespace(vEgo=v, leftBlinker=True, rightBlinker=False, steeringPressed=False, steeringTorque=0.0, leftBlindspot=True,
                       rightBlindspot=False, blindspotFresh=True, brakePressed=False, cruiseState=SimpleNamespace(available=True))
  rear = 24.0
  if rear_fast:
    cs.sideCells = cells(left=cell(True, rear))
  cc = SimpleNamespace(enabled=True, latActive=True)
  dm = SimpleNamespace(disableReason=0, alertLevel=0)
  y, psi, k_act, last = y0, yd0 / v, k0, k0
  alc.started(LCD.left)
  sm = {"carState": cs, "carControl": cc, "driverMonitoringState": dm, "kovaDriverMonitoring": dm, "controlsState": SimpleNamespace(curvature=k_act)}
  for _ in range(16 if rear_fast else 6):  # the lane change going on (driver_pushes needs 0.2 s without the driver's hands)
    alc.update(sm, lanes(y, psi), LCS.laneChangeStarting, 0.9)
    if rear_fast:
      rear = max(rear - 10.0 * DT_MDL, 5.0)
      cs.sideCells = cells(left=cell(True, rear))
  assert alc.abort_reason(LCD.left) == "blindspot"
  alc.begin_return()
  out, ended = [], None
  for i in range(int(round(seconds / DT_MDL))):
    torque = hand(i * DT_MDL)
    cs.steeringPressed, cs.steeringTorque = torque != 0.0, torque
    sm["controlsState"] = SimpleNamespace(curvature=k_act)
    m = lanes(y, psi)
    alc.update(sm, m, LCS.off, 0.0)
    ref = _base_return_curvature(shadow(alc), m, v, last)
    k = alc.return_curvature(m, v, last)
    if not alc.returning:
      assert k is None and ref is None
      ended = i
      break
    out.append((i * DT_MDL, y, k, ref, torque, alc.plan_urgent))
    last = k
    push = -float(np.sign(torque)) * hand_deg * curvature_per_degree(vm, v)  # left torque positive, right curvature positive
    for _ in range(5):
      k_act += (k + push - k_act) * (DT_MDL / 5) / lag
      psi += k_act * v * DT_MDL / 5
      y += v * np.sin(psi) * DT_MDL / 5
    if rear_fast:
      rear = max(rear - 10.0 * DT_MDL, 5.0)
      cs.sideCells = cells(left=cell(True, rear))
  return out, ended


V68 = 68 / 3.6  # 000007d5 74 shape: 68 km/h, cancelled 0.52 m left of the original centre moving left 0.6 m/s


@pytest.mark.parametrize("hand_s", [0.0, 0.6, 1.5, 3.0])
def test_return_after_a_blindspot_cancel_is_the_function_before(hand_s):
  # no hand, or the hand toward the original lane from 0.3 s after the cancel for hand_s s: every frame the curvature the
  # function before the change gives on the same state, on the normal row (before: a blind-spot cancel is not urgent)
  out, _ = closed(V68, -0.52, -0.6, -0.0012, lambda t: BACK if 0.3 <= t < 0.3 + hand_s else 0.0, 8.0)
  assert len(out) > 20
  assert not any(r[5] for r in out)  # the normal row
  assert all(r[2] == r[3] for r in out)  # every frame, with the hand on and after it


@pytest.mark.parametrize("hand_s", [0.0, 1.5])
def test_urgent_row_only_for_a_car_from_behind_far_too_fast(hand_s):
  out, _ = closed(V68, -0.52, -0.6, -0.0012, lambda t: BACK if 0.3 <= t < 0.3 + hand_s else 0.0, 6.0, rear_fast=True)
  assert len(out) > 20
  assert all(r[5] for r in out if r[4] == 0.0 and r[0] < 0.3)  # planned on the urgent row (rear_car_fast, as before)
  assert all(r[2] == r[3] for r in out)


def test_with_the_hand_toward_the_new_lane_the_driver_wins_as_before():
  out, ended = closed(V68, -0.52, -0.6, -0.0012, lambda t: INTO if t >= 0.5 else 0.0, 4.0)
  assert ended is not None and ended * DT_MDL == pytest.approx(0.5, abs=1.5 * DT_MDL)  # the frame the hand comes on
  assert all(r[2] == r[3] for r in out)


# ---- b. no restart after the blind-spot cancel (as before)

def test_no_automatic_restart_after_the_blindspot_cancel():
  d = Drive()
  bsm_cancel(d)
  back_in_lane(d)
  d.cs.leftBlindspot = False
  d.states = []
  d.seconds(6.0)  # the warning off 6 s, the turn signal held: one start per turn signal as before
  assert all(s[0] == LCS.off for s in d.states)
  assert d.alc.block_reason(LCD.left) == "used"


# ---- 3. the start

def warning_then_off(d, side="left", on_s=1.0):
  """The turn signal on with the warning on (scene A), then the warning off; d.states from the warning going off."""
  d.blinker(side)
  if side == "left":
    d.cs.leftBlindspot = True
  else:
    d.cs.rightBlindspot = True
  d.seconds(on_s)
  d.cs.leftBlindspot = d.cs.rightBlindspot = False
  d.states = []


@pytest.mark.parametrize("mode", [MODE_AUTO, MODE_NUDGE])
def test_start_waits_three_seconds_after_the_warning(mode):
  d = Drive(mode=mode)
  warning_then_off(d)
  if mode == MODE_NUDGE:
    d.cs.steeringPressed, d.cs.steeringTorque = True, 1.0
  d.seconds(2.9)
  assert d.dh.lane_change_state == LCS.preLaneChange
  assert d.alc.side_reason(LCD.left) == "blindspot_wait"
  d.seconds(0.2)
  assert d.dh.lane_change_state == LCS.laneChangeStarting
  start = next(i for i, s in enumerate(d.states) if s[0] == LCS.laneChangeStarting)
  assert start * DT_MDL == pytest.approx(BSM_CLEAR_S, abs=1.5 * DT_MDL)


def test_without_radar_data_the_start_waits_three_seconds_too():
  d = Drive(radar=False)
  warning_then_off(d)
  d.seconds(2.9)
  assert d.dh.lane_change_state == LCS.preLaneChange and d.alc.side_reason(LCD.left) == "blindspot_wait"
  d.seconds(0.2)
  assert d.dh.lane_change_state == LCS.laneChangeStarting
  start = next(i for i, s in enumerate(d.states) if s[0] == LCS.laneChangeStarting)
  assert start * DT_MDL == pytest.approx(BSM_CLEAR_S, abs=1.5 * DT_MDL)


@pytest.mark.parametrize("distance,waits", [(24.0, True), (20.0, True), (25.0, False), (26.0, False)])
def test_start_waits_for_a_car_within_25_m_behind(distance, waits):
  # trusted rear cell (stock HDA on), the car behind not closing: within 25 m it waits; 25.0 is the end of the cell (that far
  # or farther: received qlogs 000007d5 70-84)
  d = Drive()
  d.cs.sideCells = cells(left=cell(True, distance))
  d.seconds(0.5)
  d.blinker("left")
  d.seconds(2.0)
  started = any(s[0] == LCS.laneChangeStarting for s in d.states)
  if waits:
    assert not started and d.dh.lane_change_state == LCS.preLaneChange
    assert d.alc.block_reason(LCD.left) == "rear_cells_wait" and d.alc.state == AutoState.waiting
    assert not d.alc.returning
    d.cs.sideCells = cells(left=cell(True, REAR_FAR_M))  # it falls back to the end of the cell
    d.seconds(0.9)
    assert d.dh.lane_change_state == LCS.preLaneChange  # kept 1 s
    d.seconds(0.3)
    assert d.dh.lane_change_state == LCS.laneChangeStarting
  else:
    assert started


@pytest.mark.parametrize("frames,waits", [(2, False), (3, True)])
def test_a_car_behind_counts_after_0_15_s(frames, waits):
  # held REAR_CELL_HOLD_FRAMES (0.15 s) as the rear cell block: a car seen 0.1 s does not keep the start waiting, one seen
  # 0.15 s keeps it waiting 1 s after it is gone
  d = Drive()
  d.cs.sideCells = cells()
  d.blinker("left")
  d.seconds(0.5)
  d.cs.sideCells = cells(left=cell(True, 20.0))
  d.step(frames)
  d.cs.sideCells = cells()
  d.seconds(0.7)  # 1.3-1.35 s after the turn signal
  started = [i for i, s in enumerate(d.states) if s[0] == LCS.laneChangeStarting]
  if waits:
    assert not started and d.alc.block_reason(LCD.left) == "rear_cells_wait"
    d.seconds(0.4)
    assert d.dh.lane_change_state == LCS.laneChangeStarting
    start = next(i for i, s in enumerate(d.states) if s[0] == LCS.laneChangeStarting)
    assert start * DT_MDL <= 0.5 + 0.15 + KEEP_S + 2 * DT_MDL  # kept 1 s after the car is gone
  else:
    assert started and started[0] * DT_MDL == pytest.approx(1.0, abs=DT_MDL)


def test_the_nudge_waits_for_a_car_within_25_m_too():
  d = Drive(mode=MODE_NUDGE)
  d.cs.sideCells = cells(left=cell(True, 20.0))
  d.seconds(0.5)
  d.blinker("left")
  d.cs.steeringPressed, d.cs.steeringTorque = True, 1.0
  d.seconds(2.0)
  assert d.dh.lane_change_state == LCS.preLaneChange and d.alc.side_reason(LCD.left) == "rear_cells_wait"
  assert d.alc.state == AutoState.waiting
  d.cs.sideCells = cells(left=cell(True, REAR_FAR_M))
  d.seconds(0.9)
  assert d.dh.lane_change_state == LCS.preLaneChange
  d.seconds(0.3)
  assert d.dh.lane_change_state == LCS.laneChangeStarting


@pytest.mark.parametrize("kw", [{"hda": 0}, {"fresh": False}, {"available": False}])
def test_untrusted_rear_cells_leave_the_blindspot_only(kw):
  d = Drive()
  d.cs.sideCells = cells(left=cell(True, 15.0), **kw)  # stock HDA off, a stale frame or no cells: the cells are not used
  d.blinker("left")
  d.seconds(1.1)
  assert d.dh.lane_change_state == LCS.laneChangeStarting
  start = next(i for i, s in enumerate(d.states) if s[0] == LCS.laneChangeStarting)
  assert start * DT_MDL == pytest.approx(1.0, abs=DT_MDL)


def test_a_car_within_25_m_does_not_cancel_a_lane_change():
  # it only keeps a start waiting: a lane change in progress goes on (scene B: 21.9 m, closing 2 m/s, no cancel by it)
  d = Drive()
  d.cs.sideCells = cells()
  drive_into_change(d)
  d.offset = -0.8
  d.cs.sideCells = cells(left=cell(True, 21.9))
  d.seconds(0.5)
  assert d.dh.lane_change_state == LCS.laneChangeStarting and not d.alc.returning


def test_normal_lane_change_without_a_car_behind_unchanged():
  # the warning long clear, no car behind: 1.0 s after the turn signal as before
  d = Drive()
  d.cs.sideCells = cells()
  d.blinker("left")
  d.seconds(1.1)
  start = next(i for i, s in enumerate(d.states) if s[0] == LCS.laneChangeStarting)
  assert start * DT_MDL == pytest.approx(1.0, abs=DT_MDL)


def test_after_crossing_a_warning_does_not_cancel():
  # more than half over: finished in the new lane as before
  d = Drive()
  drive_into_change(d)
  d.offset = -(0.5 * LANE_W + 0.4)
  d.step()
  assert d.alc.crossed
  d.cs.leftBlindspot = True
  d.seconds(0.5)
  assert d.dh.lane_change_state == LCS.laneChangeStarting and not d.alc.returning


def test_finished_lane_change_still_one_per_signal():
  # a lane change that ended in the new lane with the signal held does not start again (janpoo 2026-11-30 1A)
  d = Drive()
  drive_into_change(d)
  d.lane_change_prob = 0.0
  d.seconds(0.6)
  assert d.dh.lane_change_state == LCS.off
  d.seconds(5.0)
  assert d.dh.lane_change_state == LCS.off


# ---- f. kova_crossblinker_1204 as before

def test_crossing_by_hand_while_waiting_starts_no_automatic_lane_change():
  # waiting for the warning; the driver takes the car over the left line by hand and lets go in that lane with the signal
  # held: no automatic start, also once the warning has been off 3 s and more
  d = Drive()
  d.blinker("left")
  d.cs.leftBlindspot = True
  d.seconds(1.5)
  assert d.dh.lane_change_state == LCS.preLaneChange
  d.cs.steeringPressed, d.cs.steeringTorque = True, INTO
  move(d, -1.9)  # the warning on: DesireHelper does not start by the hand (blind spot), the car crosses by hand
  d.offset += LANE_W  # the model relabels its lines: the car right of the new lane centre
  move(d, 0.0)
  d.cs.steeringPressed, d.cs.steeringTorque = False, 0.0
  assert d.alc.blinker_crossed
  d.cs.leftBlindspot = False
  d.states = []
  d.seconds(BSM_CLEAR_S + 2.0)
  assert all(s[0] != LCS.laneChangeStarting for s in d.states)
  assert d.alc.block_reason(LCD.left) == "used"


# ---- g. the speed while waiting as before; c. no acceleration after the cancel (closed loop with the real
# LongitudinalPlanner)

class SpeedScene:
  """Ego from v0 at set speed `cruise`, the turn signal on to the left. phase 'wait' (preLaneChange throughout), 'cancel'
  (laneChangeStarting until cancel_at, then the return 2 s), 'crossed' (laneChangeStarting throughout). bsm: (on, off) s of
  the left warning. lead / front: (distance m, speed m/s) of the own lead and of a car ahead in the left lane (radar);
  rear: the left rear cell distance (constant)."""

  def __init__(self, v0, cruise, *, phase="cancel", cancel_at=1.0, bsm=(0.5, 9.0), lead=None, front=None, rear=None, hda=2,
               nav_link=5, enabled=True, use_feature=True, duration=10.0, model_accel=0.0, long_active=True):
    self.__dict__.update(locals())
    del self.__dict__["self"]

  def run(self):
    CP = make_cp()
    planner = LongitudinalPlanner(CP, init_v=self.v0)
    feature = LaneChangeSpeed(CP, enabled=self.enabled) if self.use_feature else None
    n = round(self.duration / DT_MDL)
    x, v, a = 0.0, self.v0, 0.0
    others = {k: list(getattr(self, k)) for k in ("lead", "front") if getattr(self, k) is not None}
    out = {k: [] for k in ("t", "v", "a", "reason", "lead", "cap", "floor")}
    lines = [[y for _ in LINE_X] for y in (row[0] for row in LINES)]
    for i in range(n):
      t = i * DT_MDL
      now = 10**12 + i * NS
      bsm = self.bsm[0] <= t < self.bsm[1]
      if self.phase == "wait":
        state, direction, auto = "preLaneChange", "left", "waiting"
      elif self.phase == "crossed":
        state, direction, auto = "laneChangeStarting", "left", "none"
      elif t < self.cancel_at:
        state, direction, auto = "laneChangeStarting", "left", "none"
      elif t < self.cancel_at + 2.0:
        state, direction, auto = "off", "none", "returning"
      else:
        state, direction, auto = "off", "none", "none"
      gap = {k: p - x for k, (p, _) in others.items()}
      points = []
      if "front" in others and gap["front"] >= 0.0:
        points.append({"trackId": 1, "dRel": gap["front"], "yRel": LANE_Y["left"], "vRel": others["front"][1] - v})
      if "lead" in others:
        points.append({"trackId": 9, "dRel": gap["lead"], "yRel": 0.0, "vRel": others["lead"][1] - v})
      tracks = car.RadarData(points=points, errors={"radarFault": False})
      sc = {"available": True, "fresh": True, "hdaIcon": self.hda, "navValid": True, "navLinkClass": self.nav_link}
      if self.rear is not None:
        sc["leftRear"] = {"status": 1, "detected": True, "distance": self.rear}
      lead = (log.RadarState.LeadData(dRel=gap["lead"], vRel=others["lead"][1] - v, vLead=others["lead"][1],
                                      vLeadK=others["lead"][1], present=True, radar=True, modelProb=1.0)
              if "lead" in others else log.RadarState.LeadData())
      sm = {
        "radarState": log.RadarState(leadOne=lead),
        "modelV2": no_model_leads(log.ModelDataV2(action={"desiredAcceleration": self.model_accel},
                                   laneLines=[{"x": LINE_X, "y": y} for y in lines],
                                   orientationRate={"t": [0.0, 1.0, 2.0, 3.0, 4.0], "x": [0.0] * 5, "y": [0.0] * 5, "z": [0.0] * 5},
                                   meta={"laneChangeState": state, "laneChangeDirection": direction})),
        "kovaModelMeta": custom.KovaModelMeta(kovaAutoLaneChange=auto),  # kova_up10_1215 5부 B: our modelV2.meta fields
        "carState": car.CarState(vEgo=v, aEgo=a, standstill=v < 0.01, vCruise=self.cruise / KPH, leftBlinker=True,
                                 rightBlinker=False, leftBlindspot=bsm, blindspotFresh=True, cruiseState={"enabled": True},
                                 sideCells=sc),
        "controlsState": log.ControlsState(longControlState=LongCtrlState.pid),
        "selfdriveState": log.SelfdriveState(personality=STANDARD),
        "vehicleParameters": log.VehicleParameters(),
        "carControl": car.CarControl(latActive=True, longActive=self.long_active),
      }
      if feature is not None:
        feature.receive_radar(tracks, now)
      planner.update(sm, now_ns=now, lane_change_speed=feature)
      plan = planner.lane_change_plan
      out["t"].append(t)
      out["v"].append(v)
      out["a"].append(a)
      out["reason"].append(feature.plan.reason if feature is not None else "")
      out["lead"].append(gap.get("lead", np.nan))
      out["cap"].append(plan.cap if plan is not None and plan.cap is not None else np.nan)
      out["floor"].append(plan.floor if plan is not None and plan.floor is not None else np.nan)
      a = float(planner.output_a_target)
      v = max(v + a * DT_MDL, 0.0)
      x += v * DT_MDL
      for k in others:
        others[k][0] += others[k][1] * DT_MDL
    return {k: np.array(val) for k, val in out.items()}

  def baseline(self):
    self.use_feature = False
    try:
      return self.run()
    finally:
      self.use_feature = True


V60 = 60 * KPH


def test_no_acceleration_after_the_blindspot_cancel():
  # c: cancelled 1.0 s after the start with the warning on, the turn signal held: the planner as without the lane change
  # speed (before the change too: no boost), never over the set speed
  scene = SpeedScene(V60, V60, duration=12.0)
  r, base = scene.run(), scene.baseline()
  assert r["v"].max() <= V60 + 1e-3
  np.testing.assert_allclose(r["v"], base["v"], atol=1e-9)
  np.testing.assert_allclose(r["a"], base["a"], atol=1e-9)


def test_waiting_without_a_car_behind_slows_as_before():
  # no car behind: the side front fit as before
  scene = SpeedScene(25.0, 25.0, phase="wait", bsm=(0.0, 0.0), front=(25.0, 20.0), duration=8.0)
  r = scene.run()
  assert r["a"].min() < -0.3 and r["a"].min() >= -1.0 - 1e-6


def test_a_car_behind_beyond_25_m_slows_as_before():
  # the rear cell at its end (25.0: that far or farther): no car behind, the side front fit as before
  scene = SpeedScene(25.0, 25.0, phase="wait", bsm=(0.0, 0.0), front=(25.0, 20.0), rear=25.0, duration=8.0)
  r = scene.run()
  assert r["a"].min() < -0.3 and r["a"].min() >= -1.0 - 1e-6


def test_no_lane_change_changes_nothing():
  # no turn signal wait and no cancel: the planner as without the feature
  scene = SpeedScene(V60, V60, phase="crossed", bsm=(0.0, 0.0), lead=(50.0, V60 - 2.0))
  r, base = scene.run(), scene.baseline()
  np.testing.assert_allclose(r["v"], base["v"], atol=1e-9)
  np.testing.assert_allclose(r["a"], base["a"], atol=1e-9)


# ---- g. the lane change speed while waiting: as before. The same scene without the warning and the car behind gives the
# values before the change (that code reads neither the blind-spot warning nor a rear car that does not close in); here
# they must be the same, so this also holds against the code before the change.

V74 = 68 / 3.6  # 000007d5 74 19:23:58-19:24:00: 68 km/h
FRONT74 = (15.0, 72.5 / 3.6)  # a car 13-17 m ahead in the left lane at 72-73 km/h


def same_speed(r, ref):
  for k in ("v", "a", "cap", "floor"):
    np.testing.assert_array_equal(r[k], ref[k])
  assert list(r["reason"]) == list(ref["reason"])


@pytest.mark.parametrize("nav_link", [5, 1])
@pytest.mark.parametrize("bsm,rear", [((0.0, 0.0), 19.9), ((0.0, 1.0), None), ((0.0, 1.0), 19.9), ((0.0, 0.0), 8.0)])
def test_scene_74_slows_for_the_side_front_car_as_before(bsm, rear, nav_link):
  # g, scene A (74): waiting with the car behind within 25 m and/or the warning within 3 s (the start waits for them, 3):
  # the side front fit as without them, the upper limit REL_SPEED_MAX (3 m/s) under the side front car, at ACCEL_MIN
  kw = {"phase": "wait", "front": FRONT74, "duration": 6.0, "nav_link": nav_link}
  r = SpeedScene(V74, V74, bsm=bsm, rear=rear, **kw).run()
  ref = SpeedScene(V74, V74, bsm=(0.0, 0.0), **kw).run()
  same_speed(r, ref)
  assert np.nanmin(r["cap"]) == pytest.approx(FRONT74[1] - 3.0, abs=0.05)  # about 62 km/h
  assert -1.0 - 1e-6 <= r["a"].min() < -0.5  # slows, at most ACCEL_MIN (-1.0 m/s^2; the record: -1.0)


def test_the_longer_wait_keeps_the_same_upper_limit():
  # g with 3: the warning off at 1.0 s; the start came 2 s after it before the change (3.0 s), now 3 s after it (4.0 s).
  # In the longer wait (2-3 s after the warning) the side front limit goes on as without the warning
  kw = {"phase": "wait", "front": (60.0, 20.0), "duration": 8.0}
  r = SpeedScene(25.0, 25.0, bsm=(0.0, 1.0), **kw).run()
  ref = SpeedScene(25.0, 25.0, bsm=(0.0, 0.0), **kw).run()
  same_speed(r, ref)
  longer = (r["t"] >= 1.0 + 2.0) & (r["t"] < 1.0 + 3.0)
  assert np.isfinite(r["cap"][longer]).all()
  assert r["a"][longer].min() < -0.3


@pytest.mark.parametrize("bsm,rear", [((0.0, 1.0), None), ((0.0, 0.0), 19.9), ((0.0, 1.0), 19.9)])
def test_without_a_side_front_car_waiting_does_not_slow(bsm, rear):
  # g: no car ahead in the side lane: no upper limit and no slowing, with the car behind and the warning too (as before)
  scene = SpeedScene(V74, V74, phase="wait", bsm=bsm, rear=rear, duration=6.0)
  r, base = scene.run(), scene.baseline()
  assert not np.isfinite(r["cap"]).any()
  assert r["a"].min() >= -0.05
  np.testing.assert_allclose(r["v"], base["v"], atol=1e-6)
