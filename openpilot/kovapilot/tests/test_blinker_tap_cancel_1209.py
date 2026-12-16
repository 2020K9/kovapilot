"""KOVA kova_blinkcancel_1209 (janpoo 2026-12-09 19:52 'SPAS 깜빡이 취소 로직', 23:24 decisions 1 A, 2 A, 3 A; plan
kova_retap2_1209): the driver's stalk while openpilot's turn signal (SPAS) is lit or within its tail is a cancel press.

modeld's order at the model rate (NavBlinker.driver_blinkers -> AutoLaneChange.update -> DesireHelper.update ->
NavBlinker.update) with the car lamp of the received drives (kova_retap2_1209 RESULT, car rules): a press while the stock
7 flashes of the other side run stops them (SMOOTH_S) and lights nothing; any other press lights that side STOCK_LAMP_S
from the press (the same side again: 7 flashes anew from there; with openpilot's lamp only: the car's own 7, also the other
side); openpilot's request lights its side from the next frame to SMOOTH_S after it ends, none while the stalk is pressed
(opendbc spas_blinker.py).

  a the cancel press: openpilot's turn signal ends and does not come back for it, the wait is cancelled, no automatic
    lane change starts and no one-touch hold begins until both lamps have been off 1 s (at most 7 s from the last press, a
    press in it counts again); after that a one-touch is as before
  b the scenes (kova_retap2_1209, IONIQ 9): 07fb 19:48:16.85, 19:47:45.01, 19:47:21.37, 19:53:47.40, 07fc 20:00:20.64,
    07f9 08:21:36.42 (unchanged)
  c the nudge during the block changes lanes with the side check as before (decision 3 A)
  d a lane change before crossing: the other stalk cancels and steers back ('opposite_stalk', decision 2 A), the same stalk
    goes on, after crossing it goes on
  e the two press orders of janpoo 21:56 (same then other, other then other again) with decision 1 off and on
  f decision 1: off = a one-touch the same way during a hold holds anew (old test g), on = it ends the hold as a cancel press
  g the navigation turn signal alone starts no lane change and a nudge then does nothing (as before)
  h without openpilot's turn signal (no SPAS, stalk unknown, hazards, the automatic turn signal 1 in a lane change) a press
    is as before
KOVA: 콤마 깜빡이 중 레버 = 취소 누름 새 시험(옛 시험 손 0).
"""
from types import SimpleNamespace

import pytest

from openpilot.cereal import custom  # KOVA kova_up10_1215 3부: our capnp types are in custom.capnp
from openpilot.cereal import log
from openpilot.common.realtime import DT_MDL
from openpilot.kovapilot.lateral.auto_lane_change import (MODE_AUTO, TAP_BLOCK_LAMPS_OFF_S, TAP_BLOCK_MAX_S, AutoLaneChange)
from openpilot.kovapilot.navigation.nav_blinker import MODE_LANE, MODE_TURN, NavBlinker, comma_lamp
from openpilot.kovapilot.tests.test_auto_blinker import SM, navigation
from openpilot.kovapilot.tests.test_auto_lane_change import model, no_tracks
from openpilot.kovapilot.tests.test_one_touch_hold_1206 import REAR_WAIT_M, SMOOTH_S, STOCK_LAMP_S, TAP_S, hold_cp
from openpilot.kovapilot.tests.test_rear_cell_lane_change import cell, cells
from openpilot.selfdrive.controls.lib.desire_helper import DesireHelper

LCS, LCD, TS = log.LaneChangeState, log.LaneChangeDirection, custom.KovaTurnSignal
DM = log.DriverMonitoringState
KDM = custom.KovaDriverMonitoring  # kova_up10_1215 5부 B: the off reason is in kovaDriverMonitoring
SEC = 1_000_000_000


class TapCar:
  """hold / tap_off fix steering.lane_change_one_touch_hold and decision 1 (1 on); blinker the automatic turn signal mode;
  rear the side whose rear cell holds a car that keeps an automatic start waiting (None: both clear)."""

  def __init__(self, hold=1, tap_off=None, blinker=MODE_LANE, cp=None, kph=80.0, rear="left"):
    cp = cp if cp is not None else hold_cp()
    kw = {"one_touch_hold": hold}
    if tap_off is not None:
      kw["one_touch_tap_off"] = tap_off
    self.alc = AutoLaneChange(cp, mode=MODE_AUTO, **kw)
    self.nb = NavBlinker(cp, mode=blinker)
    self.nb.hold_source = self.alc.one_touch_hold  # as modeld
    self.dh = DesireHelper()
    self.cs = SimpleNamespace(vEgo=kph / 3.6, leftBlinker=False, rightBlinker=False, leftBlinkerStalk=False,
                              rightBlinkerStalk=False, blinkerStalkFresh=True, steeringPressed=False, steeringTorque=0.0,
                              steeringAngleDeg=0.0, leftBlindspot=False, rightBlindspot=False, blindspotFresh=True,
                              brakePressed=False, gearShifter="drive", buttonEvents=[], cruiseState=SimpleNamespace(available=True),
                              standstill=False, steerFaultTemporary=False, steerFaultPermanent=False, sideCells=cells())
    self.wait_side(rear)
    self.cc = SimpleNamespace(enabled=True, latActive=True, orientationNED=[0.0, 0.0, 0.0])
    self.dm = SimpleNamespace(disableReason=KDM.DisableReason.none, alertLevel=DM.AlertLevel.none)
    self.ss = SimpleNamespace(active=True, alwaysOnLateralDriverOff=False, alwaysOnLateralActive=False, personality=None)
    self.nav = navigation(None)
    self.t, self.now, self.offset, self.prob = 0.0, 10 * SEC, 0.0, 0.0
    self.stock = {"left": -1.0, "right": -1.0}  # t the stock flashes end (carState)
    self.held = {"left": False, "right": False}
    self.req_until = {"left": -1.0, "right": -1.0}  # t the lamp of openpilot's request ends (carState)
    self.hazard = False
    self.press = None
    self.aborts = []
    real = self.alc.abort_reason
    self.alc.abort_reason = lambda direction: self.aborts.append((self.t, real(direction))) or self.aborts[-1][1]
    self.log = []
    self.seconds(3.0)  # the blind spot clear long enough
    self.log = []

  def wait_side(self, side):
    self.cs.sideCells = cells(left=cell(True, REAR_WAIT_M) if side == "left" else None,
                              right=cell(True, REAR_WAIT_M) if side == "right" else None)

  def set_lamps(self):
    for side in ("left", "right"):
      on = self.hazard or self.held[side] or self.t < self.stock[side] or self.t <= self.req_until[side]
      setattr(self.cs, side + "Blinker", bool(on))

  def step(self, n=1):
    for _ in range(n):
      self.t += DT_MDL
      self.now += int(round(DT_MDL * SEC))
      if self.nav.current.valid and self.nav.current.distanceM > 0:
        self.nav.current.distanceM = max(0.0, self.nav.current.distanceM - self.cs.vEgo * DT_MDL)
      self.set_lamps()
      sm = SM({"carState": self.cs, "carControl": self.cc, "driverMonitoringState": self.dm, "kovaDriverMonitoring": self.dm, "radarTracks": no_tracks(),
               "selfdriveState": self.ss, "kovaSelfdriveState": self.ss, "kovaNavigation": self.nav}, {"kovaNavigation": self.now})
      driver = self.nb.driver_blinkers(self.cs)
      self.alc.update(sm, model(self.offset), self.dh.lane_change_state, self.prob, driver, self.now)
      self.dh.update(driver, self.cc.latActive, self.prob, self.alc)
      signal = self.nb.update(sm, self.now, self.dh.lane_change_state, self.dh.lane_change_direction)
      self.alc.publish_state(self.dh.lane_change_state)
      pressed = self.cs.leftBlinkerStalk or self.cs.rightBlinkerStalk
      for side, ts in (("left", TS.left), ("right", TS.right)):
        if signal == ts and not pressed:  # opendbc spas_blinker: no request while the driver's stalk is pressed
          self.req_until[side] = self.t + DT_MDL + SMOOTH_S
      direction = self.dh.lane_change_direction if self.dh.lane_change_direction != LCD.none else self.alc.blinker_dir
      self.log.append(SimpleNamespace(t=self.t, st=self.dh.lane_change_state, dir=self.dh.lane_change_direction, signal=signal,
                                      hold=self.alc.hold_dir, lamp=(self.cs.leftBlinker, self.cs.rightBlinker),
                                      driver=(bool(driver.leftBlinker), bool(driver.rightBlinker)),
                                      block=self.alc.block_reason(direction), tap=self.alc.tap_frames is not None,
                                      tap_now=self.alc.tap_now, ret=self.alc.returning))

  def seconds(self, s):
    self.step(int(round(s / DT_MDL)))

  def stalk(self, side, on):
    setattr(self.cs, side + "BlinkerStalk", on)

  def tap(self, side, s=TAP_S):
    other = "right" if side == "left" else "left"
    if self.t < self.stock[other]:
      self.stock[other] = self.t + SMOOTH_S  # the other side's stock flashes stop, this side stays off
    else:
      self.stock[side] = self.t + STOCK_LAMP_S
    self.press = self.t + DT_MDL
    self.stalk(side, True)
    self.seconds(s)
    self.stalk(side, False)

  def hold_stalk(self, side, s):
    self.press = self.t + DT_MDL
    self.held[side] = True
    self.stalk(side, True)
    self.seconds(s)
    self.stalk(side, False)
    self.held[side] = False
    self.stock[side] = self.t + SMOOTH_S

  def until_start(self, limit=5.0):
    for _ in range(int(round(limit / DT_MDL))):
      if self.dh.lane_change_state == LCS.laneChangeStarting:
        return self.t
      self.step()
    raise AssertionError("no lane change started")

  def since(self, t):
    return [r for r in self.log if r.t >= t - DT_MDL / 2]


def started(rows):
  return any(r.st == LCS.laneChangeStarting for r in rows)


def quiet(rows):
  """No request of openpilot, no hold, no lane change start."""
  return all(r.signal == TS.none and r.hold == LCD.none for r in rows) and not started(rows)


def one_lane_change(c, first):
  """The lane change that started at first ended and none started after it."""
  rows = c.since(first)
  end = next((i for i, r in enumerate(rows) if r.st != LCS.laneChangeStarting), None)
  return end is not None and end > 0 and not started(rows[end:])


# ---- a: the cancel press and its block

def test_the_driver_view_says_the_side_of_openpilots_lamp():
  c = TapCar(rear=None, kph=60.0)
  c.nav = navigation(13, 90.0)  # a right turn guided 90 m ahead
  c.seconds(0.5)
  view = c.nb.driver_blinkers(c.cs)
  assert c.cs.rightBlinker and not view.rightBlinker and comma_lamp(view) == "right"
  assert comma_lamp(c.cs) is None
  c.stalk("right", True)
  view = c.nb.driver_blinkers(c.cs)  # handed back to the driver as before, the side still said
  assert view.rightBlinker and comma_lamp(view) == "right"


def test_the_same_stalk_on_the_navigation_turn_signal_starts_no_lane_change_until_the_lamps_are_off():
  # before: the cancelled navigation lamp, then the car's own 7 flashes, was the driver's for DesireHelper and the automatic
  # lane change could start that way within 1 s (kova_retap2_1209 [code]); now none, the block ends 1 s after the lamps
  c = TapCar(rear=None, kph=60.0)
  c.prob = 0.9
  c.nav = navigation(13, 90.0)
  c.seconds(2.0)
  assert c.log[-1].signal == TS.right
  c.tap("right")
  press = c.press
  c.seconds(9.0)
  after = c.since(press)
  assert after[0].tap_now and not started(after) and all(r.signal == TS.none for r in after)
  waits = [r for r in after if r.st == LCS.preLaneChange]
  assert waits and all(r.block in ("tap_cancel", "cancelled") for r in waits)
  off = next(r.t for r in after if not r.lamp[0] and not r.lamp[1])
  assert off - press == pytest.approx(STOCK_LAMP_S - DT_MDL, abs=2 * DT_MDL)  # the car's own 7 flashes
  end = next(r.t for r in after if not r.tap)
  assert end - off == pytest.approx(TAP_BLOCK_LAMPS_OFF_S, abs=2 * DT_MDL) and c.alc.tap_end == "lamps_off"
  # after the block a one-touch is as before: the hold and the automatic start
  c.tap("left")
  c.seconds(3.0)
  rows = c.since(c.press)
  assert not any(r.tap for r in rows) and any(r.hold == LCD.left for r in rows) and started(rows)


def test_a_held_stalk_ends_the_block_7_s_after_its_press_and_a_press_in_it_counts_again():
  c = TapCar(rear=None, kph=60.0)
  c.prob = 0.9
  c.nav = navigation(13, 90.0)
  c.seconds(2.0)
  c.hold_stalk("right", 10.0)
  first = c.press
  end = next(r.t for r in c.since(first) if not r.tap)
  assert end - first == pytest.approx(TAP_BLOCK_MAX_S, abs=2 * DT_MDL) and c.alc.tap_end == "time"
  assert not started(c.log)  # past the block the held turn signal stays cancelled (as braking)
  # a press during the block counts again from it
  c = TapCar(rear=None, kph=60.0)
  c.nav = navigation(13, 90.0)
  c.seconds(2.0)
  c.tap("right")
  c.seconds(3.0)
  c.hold_stalk("right", 9.0)
  second = c.press
  end = next(r.t for r in c.since(second) if not r.tap)
  assert end - second == pytest.approx(TAP_BLOCK_MAX_S, abs=2 * DT_MDL)


# ---- b: the scenes of the received drives

@pytest.mark.parametrize("press", [False, True])
def test_scene_19_48_16_the_other_stalk_just_before_the_start_starts_nothing(press):
  # 07fb 19:48:16.85 (56 km/h): the left hold waited, the right stalk 0.22 s, +0.04 s the left automatic lane change started
  # and the driver steered right to cancel it +1.19 s. Without the press the start comes 0.9-1.15 s after the side clears.
  c = TapCar(kph=56.0)
  c.prob = 0.9
  c.tap("left")
  c.seconds(0.85)
  assert c.alc.hold_dir == LCD.left
  c.wait_side(None)
  cleared = c.t
  c.seconds(0.8)
  assert c.dh.lane_change_state == LCS.preLaneChange
  if press:
    c.tap("right", 0.22)
  c.seconds(8.0)
  if not press:
    start = next(r.t for r in c.log if r.st == LCS.laneChangeStarting)
    assert 0.9 <= start - cleared <= 1.15
    return
  after = c.since(c.press)
  assert after[0].tap_now and c.alc.hold_end == "opposite_stalk"
  assert quiet(after) and not started(c.log)
  assert not any(r.lamp[1] for r in after)  # the car stops the left flashes and lights nothing on the right


def test_scene_19_47_45_the_other_stalk_while_holding_cancels_the_wait_at_the_press():
  # 07fb 19:47:45.01 (49 km/h): the right hold waited ('Waiting for Right Lane to Clear'), the left stalk 0.16 s in the 2nd
  # stock flash: the request ended +0.01 s, the right flashes +0.37 s, the wait +0.93 s; now its automatic start is cancelled
  # at the press, the wait state ends with the lamp as before
  c = TapCar(rear="right", kph=49.0)
  c.tap("right")
  c.seconds(1.2)
  assert c.alc.hold_dir == LCD.right and c.dh.lane_change_state == LCS.preLaneChange
  c.tap("left", 0.16)
  c.wait_side(None)
  c.seconds(8.0)
  after = c.since(c.press)
  assert after[0].tap_now and after[0].block in ("tap_cancel", "cancelled") and c.alc.hold_end == "opposite_stalk"
  assert quiet(after)
  off = next(r.t for r in after if r.st == LCS.off)
  assert off - c.press <= SMOOTH_S + 3 * DT_MDL


@pytest.mark.parametrize("late", [False, True])
def test_scene_19_47_21_the_other_stalk_just_after_the_start_cancels_the_lane_change(late):
  # 07fb 19:47:21.37 (56 km/h): a right one-touch held 14.8 s, the right lane change had started 0.02 s before the left stalk
  # 0.14 s; the car lit the left 7 flashes and the lane change went on right until the driver steered left (+1.58 s).
  # late: the car's left lamp one frame after the press (then DesireHelper waits left: blocked)
  c = TapCar(rear="right", kph=56.0)
  c.prob = 0.9
  c.tap("right")
  c.seconds(13.0)
  assert c.alc.hold_dir == LCD.right
  c.wait_side(None)
  c.until_start()
  assert c.alc.hold_end == "started"
  if late:
    c.press = c.t + DT_MDL
    c.stalk("left", True)
    c.step()
    c.stock["left"] = c.t + STOCK_LAMP_S
    c.step(2)
    c.stalk("left", False)
  else:
    c.tap("left", 0.14)
  c.seconds(7.0)
  after = c.since(c.press)
  assert (after[0].t, "opposite_stalk") in c.aborts and after[0].st == LCS.off and after[0].ret
  assert quiet(after)  # no right request, no left automatic lane change from the car's left flashes
  waits = [r for r in after if r.st == LCS.preLaneChange]
  assert all(r.block in ("returning", "tap_cancel", "cancelled") for r in waits)
  assert bool(waits) == late  # with the lamp in the press frame DesireHelper takes it as on already (one lane per signal)


@pytest.mark.parametrize("steer", [False, True])
def test_scene_20_00_20_the_same_stalk_during_the_lane_change_goes_on(steer):
  # 07fc 20:00:20.64 (34 km/h): a left one-touch, the left lane change 0.33 s later, the left stalk 0.13 s 1.09 s into it;
  # the driver had steered right from 0.42 s before the press and the lane change ended +0.10 s by that (0.5 s rule)
  c = TapCar(rear=None, kph=34.0)
  c.prob = 0.9
  c.tap("left")
  start = c.until_start()
  c.seconds(1.09 - (0.42 if steer else 0.0))
  if steer:
    c.cs.steeringPressed, c.cs.steeringTorque = True, -350.0  # right, against the left lane change
    c.seconds(0.42)
  c.tap("left", 0.13)
  c.seconds(1.0)
  after = c.since(c.press)
  reasons = [why for t, why in c.aborts if t >= c.press and why]
  assert after[0].tap_now and start < c.press
  if steer:
    assert reasons[0] == "opposite_steer" and "opposite_stalk" not in reasons
    end = next(r.t for r in after if r.st == LCS.off)
    assert end - (c.press - 0.42) == pytest.approx(0.5, abs=2 * DT_MDL)
  else:
    assert not reasons and all(r.st == LCS.laneChangeStarting for r in after)
    assert all(r.signal == TS.none for r in after)  # its turn signal ends for the stalk as before


@pytest.mark.parametrize("kph", [22.0, 60.0])
def test_scene_19_53_47_the_same_stalk_on_the_navigation_turn_signal(kph):
  # 07fb 19:53:47.40 (22 km/h): the right turn signal of the navigation 2.7 s on, the right stalk 0.13 s; the car flashed
  # 7 times anew and nothing started (below 30 km/h); now the block as well, and nothing starts at 60 km/h either
  c = TapCar(rear=None, kph=kph)
  c.prob = 0.9
  c.nav = navigation(13, 40.0 if kph < 30 else 90.0)
  c.seconds(2.7)
  assert c.log[-1].signal == TS.right and c.nb.reason == "turn"
  c.tap("right", 0.13)
  c.seconds(8.0)
  after = c.since(c.press)
  assert after[0].tap_now and any(r.tap for r in after) and quiet(after)
  assert c.nb.stop_reason == "stalk"


def test_scene_08_21_36_a_one_touch_without_openpilots_turn_signal_is_unchanged():
  # 07f9 08:21:36.42 (51 km/h): a left one-touch with no turn signal of openpilot before it: the hold and the automatic start
  c = TapCar(rear=None, kph=51.0)
  c.prob = 0.9
  c.tap("left")
  c.seconds(3.0)
  assert not any(r.tap for r in c.log) and any(r.hold == LCD.left for r in c.log) and started(c.log)


# ---- c: the nudge during the block (decision 3 A)

@pytest.mark.parametrize("blindspot", [False, True])
def test_the_nudge_during_the_block_changes_lanes_with_the_side_check(blindspot):
  c = TapCar(rear=None, kph=60.0)
  c.prob = 0.9
  c.nav = navigation(13, 90.0)
  c.seconds(2.0)
  c.tap("right")
  c.seconds(1.0)
  c.cs.rightBlindspot = blindspot
  nudge = c.t + DT_MDL
  c.cs.steeringPressed, c.cs.steeringTorque = True, -1.0  # towards the right (left positive)
  c.seconds(0.5)
  rows = c.since(nudge)
  assert started(rows) == (not blindspot)
  assert all(r.tap for r in rows)  # within the block
  if not blindspot:
    assert c.alc.active_dir == LCD.right and not c.alc.active_auto  # the driver's lane change


def test_steering_the_other_way_during_the_block_still_cancels():
  c = TapCar(rear=None, kph=60.0)
  c.nav = navigation(13, 90.0)
  c.seconds(2.0)
  c.tap("right")
  c.seconds(1.0)
  c.cs.steeringPressed, c.cs.steeringTorque = True, 1.0  # to the left
  c.seconds(0.5)
  assert c.alc.cancelled and not started(c.log)


# ---- d: a lane change before crossing (decision 2 A)

@pytest.mark.parametrize("side,crossed,cancels", [("left", False, True), ("right", False, False), ("left", True, False)])
def test_a_cancel_press_during_the_lane_change(side, crossed, cancels):
  c = TapCar(rear=None, kph=60.0)
  c.prob = 0.9
  c.tap("right")
  c.until_start()
  c.seconds(0.5)
  if crossed:
    c.offset = 2.2  # the car centre 0.4 m past the right line (CROSSED_PAST 0.3)
    c.step()
    assert c.alc.crossed
  c.tap(side)
  c.seconds(2.0)
  after = c.since(c.press)
  assert after[0].tap_now
  assert ((after[0].t, "opposite_stalk") in c.aborts) == cancels
  if cancels:
    assert after[0].st == LCS.off and after[0].ret and not started(after)
  else:
    assert all(r.st == LCS.laneChangeStarting for r in after)
  assert all(r.signal == TS.none for r in after)


def test_after_a_lane_change_the_same_stalk_starts_no_second_one():
  # 0.1-4: the same way during the lane change (openpilot's lane change turn signal lit) goes on; the car's flashes from
  # that press start no lane change after it ends
  c = TapCar(rear=None, kph=60.0)
  c.prob = 0.9
  c.tap("right")
  first = c.until_start()
  c.seconds(1.0)
  c.tap("right")
  c.seconds(1.0)
  c.prob = 0.0  # the model is in the new lane: the lane change ends
  c.seconds(6.0)
  assert one_lane_change(c, first)


# ---- e: the two press orders (janpoo 21:56) with decision 1 off and on

@pytest.mark.parametrize("tap_off", [0, 1])
def test_order_same_then_other(tap_off):
  c = TapCar(tap_off=tap_off)
  c.prob = 0.9
  c.tap("left")
  c.seconds(6.5)  # past the stock flashes: only openpilot's lamp
  assert c.alc.hold_dir == LCD.left
  c.tap("left")
  first = c.press
  c.seconds(2.0)
  between = c.since(first)
  if tap_off:
    assert between[0].tap_now and quiet(between[1:])  # the hold ends, no new one
  else:
    assert not between[0].tap_now and any(r.hold == LCD.left for r in between[5:])  # holds anew, as before
  c.tap("right")
  c.wait_side(None)
  c.seconds(8.0)
  after = c.since(c.press)
  assert after[0].tap_now and quiet(after[1:])


@pytest.mark.parametrize("tap_off", [0, 1])
def test_order_other_then_other_again(tap_off):
  c = TapCar(tap_off=tap_off)
  c.prob = 0.9
  c.tap("left")
  c.seconds(6.5)
  c.tap("right")  # only openpilot's lamp: the car lights the right 7 flashes
  first = c.press
  c.wait_side(None)
  c.seconds(1.5)
  assert any(r.lamp[1] and r.st == LCS.preLaneChange for r in c.since(first))  # the right lamp is the driver's: blocked
  c.tap("left")  # the right flashes run: the car stops them, the left stays off
  c.seconds(8.0)
  assert quiet(c.since(first)[1:])
  assert c.since(c.press)[0].tap_now


# ---- f: decision 1

def test_decision_1_off_holds_anew_on_ends_the_hold():
  for tap_off, holds_anew in ((None, True), (0, True), (1, False)):
    c = TapCar(tap_off=tap_off)
    c.tap("left")
    c.seconds(15.0)
    c.tap("left")
    c.seconds(3.0)
    after = c.since(c.press)
    assert any(r.hold == LCD.left for r in after) == holds_anew, tap_off
    assert any(r.tap for r in after) == (not holds_anew), tap_off


# ---- g: the navigation turn signal alone (janpoo 23:24: no automatic lane change from it yet)

def test_the_navigation_turn_signal_alone_starts_no_lane_change_and_a_nudge_does_nothing():
  c = TapCar(rear=None, kph=60.0)
  c.prob = 0.9
  c.nav = navigation(13, 90.0)
  c.seconds(3.0)
  assert all(r.signal == TS.right for r in c.log[1:]) and all(r.st == LCS.off for r in c.log)
  c.cs.steeringPressed, c.cs.steeringTorque = True, -1.0  # the driver steers right
  c.seconds(1.0)
  assert all(r.st == LCS.off for r in c.log) and not any(r.tap for r in c.log)


# ---- h: as before without openpilot's turn signal

@pytest.mark.parametrize("case", ["no_spas", "stalk_unknown", "hazards", "tail_over"])
def test_a_press_without_openpilots_turn_signal_is_as_before(case):
  c = TapCar(rear=None, kph=60.0, cp=hold_cp(spas=False) if case == "no_spas" else None)
  c.prob = 0.9
  c.nav = navigation(13, 90.0)
  if case == "hazards":
    c.hazard = True
  c.seconds(2.0)
  if case == "stalk_unknown":
    c.cs.blinkerStalkFresh = False
  if case == "tail_over":
    c.nav = navigation(None)
    c.cc.latActive = False  # the turn signal goes off; its tail ends with the lamp off 1 s
    c.seconds(4.0)
    c.cc.latActive = True
  c.tap("right")
  c.seconds(2.0)
  assert not any(r.tap for r in c.since(c.press))


def test_without_the_lane_change_turn_signal_the_other_stalk_in_a_lane_change_is_as_before():
  # the automatic turn signal 1: openpilot lights nothing in a lane change, the other stalk then goes on as before
  c = TapCar(hold=0, blinker=MODE_TURN, rear=None, kph=60.0)
  c.prob = 0.9
  c.tap("left")
  c.until_start()
  c.seconds(0.5)
  c.tap("right")
  c.seconds(1.0)
  after = c.since(c.press)
  assert not any(r.tap for r in after) and all(r.st == LCS.laneChangeStarting for r in after)


def test_without_the_lane_change_turn_signal_the_same_stalk_in_a_lane_change_starts_no_second_one():
  # 0.1-4: with no turn signal of openpilot in the lane change the code before already starts no second lane change from
  # the same stalk (one lane per turn signal, DesireHelper), unchanged
  c = TapCar(hold=0, blinker=MODE_TURN, rear=None, kph=60.0)
  c.prob = 0.9
  c.tap("left")
  first = c.until_start()
  c.seconds(1.0)
  c.tap("left")
  c.seconds(1.0)
  c.prob = 0.0
  c.seconds(6.0)
  assert not any(r.tap for r in c.log)
  assert one_lane_change(c, first)
