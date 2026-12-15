"""Leaving a turn by driving personality (janpoo 2026-11-30 1A, 2A, 3): the launch state of
kovapilot/longitudinal/launch_profile.py with the same table (kovapilot/config/personality_weights.py LAUNCH_PROFILE)
also limits the acceleration in a turn and after it."""
import random
from math import sqrt

import pytest
from opendbc.car.interfaces import ACCEL_MAX

from openpilot.cereal import log
from openpilot.common.realtime import DT_MDL
from openpilot.kovapilot.config.personality_weights import LAUNCH_PROFILE
from openpilot.kovapilot.longitudinal.launch_profile import (RELEASE_SPEED_BP, TURN_EXIT_NS, TURN_TOTAL_ACCEL, LaunchPhase,
                                                             LaunchProfile, turn_accel_limit)

P = log.LongitudinalPersonality
LEVELS = (P.aggressive, P.standard, P.relaxed, P.moreRelaxed)
DT_NS = int(DT_MDL * 1e9)
CAPS = {P.aggressive: 2.0, P.standard: 1.6, P.relaxed: 1.2, P.moreRelaxed: 0.9}


def kph(value):
  return value / 3.6


def drive(profile, i, *, v, radius=None, target=2.0, prev=2.0, should_stop=False, standing=False, allowed=True):
  curvature = 0.0 if radius is None else 1.0 / radius
  return profile.constrain(None, allowed=allowed, standing=standing, v_ego=v, should_stop=should_stop, target_accel=target,
                           previous_accel=prev, now_ns=1_000_000_000 + i * DT_NS, dt=DT_MDL,
                           lat_accel=v * v * curvature, curvature=curvature)


def test_turn_limit_by_lateral_acceleration():
  assert TURN_TOTAL_ACCEL == ACCEL_MAX == 2.0
  # a 15 m intersection radius: 15 km/h takes 1.16 m/s^2 sideways and leaves about 1.6, 20 km/h takes 2.06 and leaves 0
  assert turn_accel_limit(kph(15) ** 2 / 15) == pytest.approx(1.63, abs=0.01)
  assert turn_accel_limit(kph(20) ** 2 / 15) == 0.0
  assert turn_accel_limit(0.0) == 2.0
  assert turn_accel_limit(-1.2) == pytest.approx(1.6)
  assert turn_accel_limit(float("nan")) == 2.0  # an unusable value is no turn (as before)


def test_turn_limit_in_the_state_level_1():
  profile = LaunchProfile(LAUNCH_PROFILE[P.aggressive])
  out, stop = drive(profile, 0, v=kph(15), radius=15)
  assert out == pytest.approx(sqrt(4 - (kph(15) ** 2 / 15) ** 2)) and not stop
  assert profile.phase == LaunchPhase.turn
  assert drive(profile, 1, v=kph(20), radius=15) == (0.0, False)  # no acceleration, no brake: the planner's own decel wins
  # a 300 m bend at 90 km/h (2.08 m/s^2 sideways): no acceleration either, any speed
  assert drive(LaunchProfile(LAUNCH_PROFILE[P.aggressive]), 0, v=kph(90), radius=300)[0] == 0.0


@pytest.mark.parametrize("level", LEVELS)
def test_turn_cap_by_level(level):
  # a slow, gentle turn (40 m radius at 10 km/h, 0.19 m/s^2 sideways): the level's launch cap
  profile = LaunchProfile(LAUNCH_PROFILE[level])
  assert drive(profile, 0, v=kph(10), radius=40)[0] == pytest.approx(min(CAPS[level], turn_accel_limit(kph(10) ** 2 / 40)))
  # the tight turn: the smaller of the level cap and the lateral limit
  profile = LaunchProfile(LAUNCH_PROFILE[level])
  assert drive(profile, 0, v=kph(15), radius=15)[0] == pytest.approx(min(CAPS[level], 1.631), abs=0.01)


@pytest.mark.parametrize("level", (P.standard, P.relaxed, P.moreRelaxed))
def test_turn_rise_by_level(level):
  r = LAUNCH_PROFILE[level].turn
  profile = LaunchProfile(LAUNCH_PROFILE[level])
  prev, outs = 0.0, []
  for i in range(60):
    prev, _ = drive(profile, i, v=kph(12), radius=20, prev=prev)
    outs.append(prev)
  assert outs[0] == pytest.approx(r.jerk * DT_MDL)
  assert max(b - a for a, b in zip([0.0] + outs, outs, strict=False)) <= r.jerk * DT_MDL + 1e-9


@pytest.mark.parametrize("level", (P.standard, P.relaxed, P.moreRelaxed))
def test_straight_again_then_released_20_to_40_kph(level):
  profile = LaunchProfile(LAUNCH_PROFILE[level])
  i = 0
  for i in range(20):
    drive(profile, i, v=kph(12), radius=15)
  # straight: still the turn for TURN_EXIT_NS (no early release while the wheel unwinds)
  frames = TURN_EXIT_NS // DT_NS
  for k in range(1, frames + 1):
    drive(profile, i + k, v=kph(12))
    assert profile.phase == LaunchPhase.turn
  i += frames + 1
  drive(profile, i, v=kph(12))
  assert profile.phase == LaunchPhase.ramp and profile.moved
  caps = {}
  for speed in (10, 20, 30, 39.9):
    i += 1
    caps[speed] = drive(profile, i, v=kph(speed))[0]
  assert caps[10] == caps[20] == pytest.approx(CAPS[level])
  assert caps[30] == pytest.approx((CAPS[level] + ACCEL_MAX) / 2)
  assert CAPS[level] < caps[39.9] < ACCEL_MAX
  assert drive(profile, i + 1, v=kph(40)) == (2.0, False)  # done at 40 km/h
  assert profile.phase == LaunchPhase.idle
  assert drive(profile, i + 2, v=kph(30)) == (2.0, False)  # straight driving below 40 km/h: untouched


@pytest.mark.parametrize("level", LEVELS)
def test_a_turn_above_40_kph_keeps_only_the_lateral_limit(level):
  profile = LaunchProfile(LAUNCH_PROFILE[level])
  lat = kph(50) ** 2 / 100  # 1.93 m/s^2
  assert drive(profile, 0, v=kph(50), radius=100, prev=2.0)[0] == pytest.approx(turn_accel_limit(lat))
  for k in range(1, TURN_EXIT_NS // DT_NS + 2):
    out = drive(profile, k, v=kph(50))
  assert out == (2.0, False) and profile.phase == LaunchPhase.idle  # straight above 40 km/h: done at once


@pytest.mark.parametrize("level", (P.standard, P.relaxed, P.moreRelaxed))
def test_leaving_a_turn_above_40_kph_has_no_step(level):
  # a 100 m bend at 50 km/h held the acceleration low; straight again, it rises at the level's rate until the planner's
  # target is reached, and only then the state ends
  r = LAUNCH_PROFILE[level]
  profile = LaunchProfile(r)
  prev = 0.0
  for i in range(20):
    prev, _ = drive(profile, i, v=kph(50), radius=100, prev=prev)
  outs = []
  for k in range(1, 120):
    prev, _ = drive(profile, 20 + k, v=kph(50), target=1.0, prev=prev)
    outs.append(prev)
  assert max(b - a for a, b in zip(outs, outs[1:], strict=False)) <= r.jerk * DT_MDL + 1e-9
  assert outs[-1] == 1.0 and profile.phase == LaunchPhase.idle


@pytest.mark.parametrize("level", LEVELS)
def test_deceleration_stop_and_driver_win_in_a_turn(level):
  profile = LaunchProfile(LAUNCH_PROFILE[level])
  drive(profile, 0, v=kph(15), radius=15)
  assert drive(profile, 1, v=kph(15), radius=15, target=-1.2) == (-1.2, False)
  assert drive(profile, 2, v=kph(1), radius=15, target=-0.6, should_stop=True) == (-0.6, True)
  assert drive(profile, 3, v=kph(15), radius=15, target=1.9, allowed=False) == (1.9, False)  # pedals, gear, cancel
  assert profile.phase == LaunchPhase.idle


@pytest.mark.parametrize("level", LEVELS)
def test_only_lowers_and_never_clears_a_stop_with_turns(level):
  rng = random.Random(level * 7 + 1)
  profile = LaunchProfile(LAUNCH_PROFILE[level])
  prev, v, radius = 0.0, 0.0, None
  for i in range(4000):
    target = rng.uniform(-3.5, 2.5)
    should_stop = rng.random() < 0.15
    if rng.random() < 0.05:
      v = rng.choice((0.0, 0.0, 1.0, 4.0, 8.0, 12.0, 20.0))
    if rng.random() < 0.05:
      radius = rng.choice((None, None, 10.0, 15.0, 40.0, 120.0, 400.0))
    out, stop = drive(profile, i, v=v, radius=radius, target=target, should_stop=should_stop, prev=prev, standing=v == 0.0,
                      allowed=rng.random() > 0.02)
    assert out <= target
    assert stop or not should_stop
    if should_stop:
      assert stop and out <= target
    elif target <= 0.0:
      assert out == target
    prev = out


@pytest.mark.parametrize("level", (P.relaxed, P.moreRelaxed))
def test_launch_into_a_turn_keeps_the_launch(level):
  # stopped with the wheel turned at an intersection: the hold and the creep cap as on a straight launch
  r = LAUNCH_PROFILE[level]
  profile = LaunchProfile(r)
  i = 0
  while drive(profile, i, v=0.0, radius=10, standing=True, target=1.0, prev=0.0) == (0.0, True):
    i += 1
  assert i == r.start_hold_ns // DT_NS
  prev = 0.0
  for k in range(30):  # rolling below 0.3 m/s in the turn (kova_relaunch_1207: no creep cap any more, the turn cap)
    prev, _ = drive(profile, i + 1 + k, v=0.1, radius=10, target=1.5, prev=prev)
    assert prev <= r.turn.accel_cap + 1e-9
  assert profile.phase == LaunchPhase.turn and not profile.moved
  # moved, in the turn: the level cap, then a standstill is a new launch
  drive(profile, i + 40, v=kph(8), radius=10, prev=2.0)
  assert profile.moved
  drive(profile, i + 41, v=0.0, radius=10, standing=True, target=-0.5, should_stop=True)
  assert profile.phase == LaunchPhase.stopped


def test_release_speeds_are_the_launch_ones():
  assert RELEASE_SPEED_BP == pytest.approx((kph(20), kph(40)))
