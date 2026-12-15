"""KOVA automatic turn signal, the 2026-12-03 turn changes (janpoo 16:41 approved the 16:34 plan, kovapilot
navigation/nav_blinker.py): turn and ramp codes, the turn start distance by speed (about 7 s, 30 m to 100 m), kept on
when stopped at a light, and turned needing the car's heading."""
import math
from types import SimpleNamespace

import pytest

from openpilot.common.realtime import DT_MDL
from openpilot.kovapilot.navigation import nav_blinker as nb
from openpilot.kovapilot.navigation.nav_blinker import MODE_LANE, MODE_TURN, NavBlinker
from openpilot.kovapilot.tests.test_auto_blinker import LCD, LCS, TS, World, navigation
# KOVA kova_adrvonly2_1210 (proposed): the KOVA flags are in CarParams.kovaFlags
from openpilot.kovapilot.tests.kova_flags_compat_1210 import kova_spas

KPH = 1 / 3.6
NOT_LIT = (6, 7, 117, 118, 123, 124)  # Y forks, 'direction', beside an underpass / overpass
LEFT_TURNS, RIGHT_TURNS = (12, 16, 17, 44, 75, 76), (13, 19, 18, 43, 73, 74)
LEFT_RAMPS, RIGHT_RAMPS = (102, 105, 112, 115), (101, 104, 111, 114)


# card set the automatic turn signal panda flag at this start (nav_blinker.SESSION_FLAG, kova_settingsapply_1203)
SESSION_CONFIGS = [SimpleNamespace(safetyModel="hyundaiCanfd", safetyParam=2048)]


def side_of(code):
  return TS.left if code in LEFT_TURNS + LEFT_RAMPS else TS.right


def at(w, code, distance, kph):
  """The guide point at exactly distance (a fresh report the guide distance is not moved by), the car at kph."""
  w.cs.vEgo = kph * KPH
  w.nav = navigation(code, distance)
  w.nav_ns = w.now
  return w.step(nav=False)


def lit_turn(kph=40.0, code=12, distance=50.0, w=None):
  w = w or World()
  assert at(w, code, distance, kph) == side_of(code)
  return w


def stop(w):
  """Stopped at a light: controlsd turns latActive off at a stop (at or below 0.3 m/s); cruise or always-on still asks."""
  w.cs.vEgo, w.cs.standstill = 0.0, True
  w.step()  # carControl from controlsd still had the car moving
  w.cc.latActive = False


def turning(w, steer, yaw_rate_deg, frames):
  """The wheel at steer degrees (left positive), the heading turning yaw_rate_deg per second (NED: right positive)."""
  w.cs.steeringAngleDeg, w.yaw_rate = steer, math.radians(yaw_rate_deg)
  return w.step(frames)


# ---- 1 the codes
@pytest.mark.parametrize("code", NOT_LIT)
def test_forks_passed_straight_do_not_light(code):
  for kph, distance in ((60.0, 90.0), (20.0, 20.0), (0.0, 10.0)):
    w = World()
    assert at(w, code, distance, kph) == TS.none
    assert w.step(20) == TS.none
  assert code not in nb.TURN_TYPES


def test_two_oclock_right_turn_lights_the_right_side():
  w = World()
  assert at(w, 18, 60.0, 40.0) == TS.right
  assert nb.TURN_CODES[18] == nb.RIGHT


def test_left_and_right_codes_pair_up():
  turns, ramps = nb.TURN_CODES, nb.RAMP_CODES
  assert sorted(c for c, s in turns.items() if s == nb.LEFT) == sorted(LEFT_TURNS)
  assert sorted(c for c, s in turns.items() if s == nb.RIGHT) == sorted(RIGHT_TURNS)
  assert sorted(c for c, s in ramps.items() if s == nb.LEFT) == sorted(LEFT_RAMPS)
  assert sorted(c for c, s in ramps.items() if s == nb.RIGHT) == sorted(RIGHT_RAMPS)
  assert nb.TURN_TYPES == {**turns, **ramps} and not set(turns) & set(ramps)
  for code in LEFT_TURNS + RIGHT_TURNS + LEFT_RAMPS + RIGHT_RAMPS:
    assert at(World(), code, 30.0, 10.0) == side_of(code), code
  for code in (14, *range(131, 143), 153, 154, 249, 201, 11, 119, 120, 121, 122):  # U-turn, rotaries, tollgates, ...
    assert code not in nb.TURN_TYPES, code


# ---- 2 the start distance
def test_turn_start_distance_by_speed():
  assert nb.turn_start_distance(12, 60 * KPH) == 100.0
  assert nb.turn_start_distance(12, 40 * KPH) == pytest.approx(77.78, abs=0.01)
  assert nb.turn_start_distance(13, 20 * KPH) == pytest.approx(38.89, abs=0.01)
  assert nb.turn_start_distance(18, 10 * KPH) == 30.0 and nb.turn_start_distance(18, 0.0) == 30.0
  assert nb.turn_start_distance(12, 120 * KPH) == 100.0
  for code in LEFT_RAMPS + RIGHT_RAMPS:
    assert nb.turn_start_distance(code, 0.0) == 100.0 and nb.turn_start_distance(code, 120 * KPH) == 100.0


@pytest.mark.parametrize("code,kph,distance,lit", [
  (12, 60.0, 100.0, True), (12, 60.0, 100.5, False),
  (13, 40.0, 80.0, False), (13, 40.0, 77.0, True),
  (16, 10.0, 31.0, False), (16, 10.0, 30.0, True),
  (18, 20.0, 40.0, False), (18, 20.0, 38.0, True),
  (101, 10.0, 100.0, True), (102, 10.0, 100.0, True), (104, 0.0, 100.0, True), (115, 10.0, 100.5, False),
])
def test_turn_comes_on_about_7s_ahead_ramps_at_100m(code, kph, distance, lit):
  assert at(World(), code, distance, kph) == (side_of(code) if lit else TS.none)


def test_slow_approach_lights_at_30m():
  w = World()
  w.cs.vEgo = 10 * KPH
  w.nav = navigation(12, 60.0)
  assert w.until(30.0 + 0.2) == TS.none  # 10 km/h: not before 30 m
  w.until(30.0)
  assert w.signal == TS.left
  assert w.nav.current.distanceM == pytest.approx(30.0, abs=10 * KPH * DT_MDL)


def test_turn_signal_stays_on_when_the_car_slows_down():
  w = lit_turn(kph=60.0, distance=95.0)
  w.cs.vEgo = 10 * KPH  # its start distance is now 30 m, the point still about 90 m ahead
  assert w.step(40) == TS.left
  assert w.nav.current.distanceM > 80.0
  w.cs.vEgo = 2 * KPH
  assert w.step(40) == TS.left


# ---- 3 stopped at a light
@pytest.mark.parametrize("steering", ["cruise", "always_on"])
def test_stopped_at_a_light_keeps_the_turn_signal(steering):
  w = World()
  if steering == "always_on":  # no cruise: always-on lateral alone
    w.cc.enabled = False
    w.ss.active, w.ss.alwaysOnLateralActive = False, True
  lit_turn(kph=20.0, distance=25.0, w=w)
  stop(w)
  assert w.step(round(60 / DT_MDL)) == TS.left  # a minute at the light
  w.cs.vEgo, w.cs.standstill = 0.5, False  # pulling away, carControl a frame behind
  assert w.step() == TS.left
  w.cc.latActive = True
  w.cs.vEgo = 5.0
  assert w.step(10) == TS.left
  while w.step() == TS.left:  # the point + 30 m as before
    pass
  assert w.nb.stop_reason == "passed"


@pytest.mark.parametrize("change,why", [("stalk", "stalk"), ("cancel_button", "cancel"), ("disengage", "cancel"),
                                         ("gear", "gear"), ("fault_temporary", "lat_off"), ("fault_permanent", "lat_off"),
                                         ("lfa_off", "lat_off"), ("nav_lost", "nav_lost"), ("other_lamp", "opposite_lamp")])
def test_stopped_turn_signal_still_stops_at_once(change, why):
  w = lit_turn(kph=20.0, distance=25.0)
  stop(w)
  assert w.step(20) == TS.left
  if change == "stalk":
    w.cs.leftBlinkerStalk = True
  elif change == "cancel_button":
    w.cs.buttonEvents = [SimpleNamespace(type="cancel", pressed=True)]
  elif change == "disengage":
    w.cc.enabled = False
  elif change == "gear":
    w.cs.gearShifter = "park"
  elif change == "fault_temporary":
    w.cs.steerFaultTemporary = True
  elif change == "fault_permanent":
    w.cs.steerFaultPermanent = True
  elif change == "lfa_off":  # the driver turned the steering off with the LFA button: steering not requested
    w.ss.alwaysOnLateralDriverOff = True
  elif change == "nav_lost":
    w.nav.source = "kovaNaviLegacy"
  elif change == "other_lamp":
    w.lamp = False
    w.cs.rightBlinker = True
  assert w.step() == TS.none
  assert w.nb.stop_reason == why


@pytest.mark.parametrize("distance,lit", [(31.0, False), (30.0, True), (12.0, True)])
def test_turn_comes_on_while_stopped_within_30m(distance, lit):
  w = World()
  w.nav = navigation(None)
  w.step()
  stop(w)
  w.step(20)
  assert at(w, 12, distance, 0.0) == (TS.left if lit else TS.none)
  assert w.step(40) == (TS.left if lit else TS.none)


def test_stopped_without_steering_requested_does_not_light():
  # cruise off and always-on lateral off: latActive false is not only the stop
  w = World()
  w.nav = navigation(None)
  w.step()
  w.cc.enabled, w.ss.active, w.ss.alwaysOnLateralActive = False, False, False
  stop(w)
  w.step()
  assert at(w, 12, 20.0, 0.0) == TS.none
  assert w.step(10) == TS.none and w.nb.wait_reason == "lat_off"
  # moving with latActive false still stops it (as before)
  w = lit_turn(kph=40.0, distance=50.0)
  w.cc.latActive = False
  assert w.step() == TS.none and w.nb.stop_reason == "lat_off"


def test_stop_rule_reads_selfdrive_state_as_controlsd():
  from openpilot.kovapilot.bridges.always_lateral_runtime import steering_requested
  for active in (False, True):
    for driver_off in (False, True):
      for always_on in (False, True):
        ss = SimpleNamespace(active=active, alwaysOnLateralDriverOff=driver_off, alwaysOnLateralActive=always_on)
        assert nb.steering_requested(ss) == steering_requested(ss)


def test_stop_rule_follows_the_cars_min_steer_speed():
  w = World()
  w.nb = NavBlinker(SimpleNamespace(brand="hyundai", kovaFlags=kova_spas(True), minSteerSpeed=2.0, safetyConfigs=SESSION_CONFIGS), mode=MODE_TURN)
  lit_turn(kph=20.0, distance=25.0, w=w)
  w.cs.vEgo = 1.5  # below minSteerSpeed: controlsd counts it as standing
  w.step()
  w.cc.latActive = False
  assert w.step(20) == TS.left


# ---- 4 turned needs the heading
def test_wheel_without_heading_does_not_end_it():
  # a bend before the point: the wheel 40 degrees left and back, the heading 10 degrees left
  w = lit_turn(kph=40.0, distance=75.0)
  assert turning(w, 40.0, -10.0, 20) == TS.left
  assert turning(w, 5.0, 0.0, 5) == TS.left
  # the heading turning the other way does not count
  assert turning(w, 40.0, 30.0, 20) == TS.left
  assert turning(w, 0.0, 0.0, 5) == TS.left


@pytest.mark.parametrize("code,sign", [(12, 1.0), (13, -1.0), (18, -1.0), (17, 1.0)])
def test_turned_and_wheel_back_ends_it(code, sign):
  w = lit_turn(kph=20.0, code=code, distance=20.0)
  w.until(0.0)
  # left: the wheel positive and the NED yaw going down; right: the wheel negative and the yaw going up
  assert turning(w, 90.0 * sign, -45.0 * sign, 20) == side_of(code)  # 45 degrees of heading
  assert turning(w, 25.0 * sign, 0.0, 2) == side_of(code)
  assert turning(w, 15.0 * sign, 0.0, 1) == TS.none
  assert w.nb.stop_reason == "turned"


def test_wheel_back_at_1kph_or_slower_does_not_end_it():
  w = lit_turn(kph=20.0, distance=20.0)
  w.until(0.0)
  assert turning(w, 200.0, -60.0, 20) == TS.left  # turned, 60 degrees of heading
  w.cs.vEgo = 1.0 * KPH  # creeping at 1 km/h
  assert turning(w, 5.0, 0.0, 20) == TS.left
  w.cs.vEgo = 1.2 * KPH
  assert w.step() == TS.none and w.nb.stop_reason == "turned"


def test_heading_counts_only_when_moving():
  # standing at the light while the pose drifts 60 degrees: not a turn
  w = lit_turn(kph=20.0, distance=20.0)
  stop(w)
  assert turning(w, 90.0, -30.0, 40) == TS.left
  w.cs.vEgo, w.cs.standstill, w.cc.latActive = 2.0, False, True
  assert turning(w, 10.0, 0.0, 5) == TS.left


def test_a_heading_jump_is_not_a_turn():
  w = lit_turn(kph=20.0, distance=20.0)
  w.cs.steeringAngleDeg = 60.0
  w.yaw = math.radians(-90.0)  # in one frame: a pose reset
  assert w.step() == TS.left
  assert turning(w, 10.0, 0.0, 5) == TS.left


def test_unknown_heading_ends_it_only_past_the_point():
  w = lit_turn(kph=20.0, distance=20.0)
  w.pose = False  # no calibrated pose: carControl.orientationNED empty
  assert turning(w, 90.0, -45.0, 20) == TS.left
  assert turning(w, 5.0, 0.0, 5) == TS.left
  while w.step() == TS.left:
    pass
  assert w.nb.stop_reason == "passed"


def test_point_plus_30m_and_300s_still_end_it():
  w = lit_turn(kph=20.0, distance=20.0)
  while w.step() == TS.left:
    pass
  assert w.nb.stop_reason == "passed"
  w = lit_turn(kph=20.0, distance=20.0)
  stop(w)
  assert w.step(round(299 / DT_MDL)) == TS.left
  w.step(round(2 / DT_MDL))
  assert w.signal == TS.none and w.nb.stop_reason == "time"


# ---- 5 the lane change turn signal (2) as before
def test_lane_change_signal_still_needs_lat_active_when_stopped():
  w = World(mode=MODE_LANE)
  w.nav = navigation(None)
  w.lc_state, w.lc_dir = LCS.laneChangeStarting, LCD.right
  assert w.step() == TS.right
  w.cs.vEgo, w.cs.standstill = 0.0, True
  w.cc.latActive = False  # stopped with steering requested and no fault: the lane change signal still stops
  assert w.step() == TS.none
  w.cc.latActive = True
  assert w.step(5) == TS.none  # stopped for this lane change, as before


def test_turn_first_then_lane_change_as_before():
  w = World(mode=MODE_LANE)
  assert at(w, 101, 90.0, 60.0) == TS.right  # a ramp lit first
  w.lc_state, w.lc_dir = LCS.laneChangeStarting, LCD.left
  assert w.step() == TS.right and w.nb.reason == "turn"
