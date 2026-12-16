"""KOVA kova_drive10_1216 (janpoo 12/16 20:03:52): a little more acceleration at every gap level while following a lead that pulls away
(kovapilot/longitudinal/follow_boost.py). KOVA: 앞차가 멀어질 때 칸별 추종 가속 덧붙임 시험."""
from types import SimpleNamespace

import pytest

from openpilot.cereal import log
from openpilot.kovapilot.longitudinal.follow_boost import (FOLLOW_BOOST, FOLLOW_BOOST_JERK, FollowBoost, following_distance,
                                                           follow_boost_values)

P = log.LongitudinalPersonality
DT = 0.05
LEVELS = (P.aggressive, P.standard, P.relaxed, P.moreRelaxed)


def lead(d=40.0, v=14.0, a=0.8, prob=0.99, radar=True, present=True):
  return SimpleNamespace(present=present, radar=radar, dRel=d, vLead=v, aLeadK=a, modelProb=prob)


def run(fb, n, **kw):
  args = {"enabled": True, "lead": lead(), "v_ego": 10.0, "a_e2e": 0.5, "should_stop_e2e": False, "held": False,
          "personality": P.moreRelaxed}
  args.update(kw)
  out = None
  for _ in range(n):
    out = fb.update(**args)
  return out


def test_table_every_level_and_order():
  # every gap level gets a boost, the shorter gap levels at least as much (1칸 ≥ 2칸 ≥ 3칸 ≥ 4칸)
  vals = [follow_boost_values(level) for level in LEVELS]
  assert all(b > 0.0 and s >= 0.0 for b, s in vals)
  assert [b for b, _ in vals] == sorted([b for b, _ in vals], reverse=True)
  assert set(FOLLOW_BOOST) == set(LEVELS)


@pytest.mark.parametrize("level", LEVELS)
def test_settles_on_bias_plus_share(level):
  fb = FollowBoost(DT)
  bias, share = follow_boost_values(level)
  out = run(fb, 200, personality=level)
  assert out == pytest.approx(0.5 + bias + share * 0.5)


def test_comes_in_at_the_jerk_limit():
  fb = FollowBoost(DT)
  first = run(fb, 1)
  assert first == pytest.approx(0.5 + FOLLOW_BOOST_JERK * DT)


@pytest.mark.parametrize("kw", [
  {"lead": None},
  {"lead": lead(radar=False)},
  {"lead": lead(present=False)},
  {"lead": lead(prob=0.3)},
  {"lead": lead(v=10.2)},        # not pulling away
  {"lead": lead(a=0.1)},         # not speeding up
  {"lead": lead(d=5.0)},         # inside the gap level's distance (6.8 m at 10 / 14 m/s, level 4)
  {"a_e2e": -0.1},               # the model brakes: left as it is
  {"should_stop_e2e": True},
  {"held": True},                # a speed cap, curve or lane change
  {"v_ego": 1.5},                # the start from a stop stays with the launch profile
  {"enabled": False},
])
def test_no_boost(kw):
  fb = FollowBoost(DT)
  a = kw.get("a_e2e", 0.5)
  assert run(fb, 50, **kw) == a


def test_drops_at_once_when_the_lead_brakes():
  fb = FollowBoost(DT)
  assert run(fb, 100) > 0.5
  assert run(fb, 1, lead=lead(a=-0.5)) == 0.5
  assert fb.boost == 0.0
  # and comes back at the jerk limit only
  assert run(fb, 1) == pytest.approx(0.5 + FOLLOW_BOOST_JERK * DT)


def test_keeps_while_the_lead_still_pulls_away_a_little():
  fb = FollowBoost(DT)
  run(fb, 100)
  assert run(fb, 10, lead=lead(v=10.3, a=0.05)) > 0.5   # hold: 0.2 m/s faster and not braking
  fb2 = FollowBoost(DT)
  assert run(fb2, 10, lead=lead(v=10.3, a=0.05)) == 0.5  # not enough to start


@pytest.mark.parametrize("level", LEVELS)
def test_gap_at_least_the_mpc_distance(level):
  # just outside the lead MPC's distance: boost; just inside: none (lead 11 m/s against our 10 m/s: 14.3 / 16.3 / 19.3 / 21.8 m)
  d = following_distance(10.0, 11.0, level)
  assert d > 10.0
  assert run(FollowBoost(DT), 50, lead=lead(d=d + 0.5, v=11.0), personality=level) > 0.5
  assert run(FollowBoost(DT), 50, lead=lead(d=d - 0.5, v=11.0), personality=level) == 0.5


def test_never_lowers_and_never_brakes():
  fb = FollowBoost(DT)
  for a in (0.0, 0.2, 0.8, 1.5):
    assert run(fb, 20, a_e2e=a) >= a
