"""Launch and lead following by driving personality, leaving a turn as before (kova_launchaccel_1205 / kova_launchaccelpush_1205,
janpoo 2026-12-05 16:14 "1. A 2. A", 17:00 "1.B 2.B 3.A").

- personality_weights.MPC_JERK_FACTOR (0.3 / 0.8 / 0.85 / 0.9, unknown: standard) is the lead MPC acceleration change factor the
  planner gives LongitudinalMpc.set_cost_weights in place of long_mpc.get_jerk_factor (0.5 / 1.0 / 1.0 / 1.0, long_mpc.py is not
  changed); the six cost weights and the four constraint weights are those of LongitudinalMpc.set_weights otherwise.
- personality_weights.TURN_PROFILE is the acceleration rise and cap from a turn on until the launch state is done: the launch
  values of before (LAUNCH_PROFILE until kova_launchaccel_1205), apart from the launch table, which only the launch from a
  standstill uses now; TURN_CRUISE_ACCEL_LIMITS keeps the cruise limits of before meanwhile.
- personality_weights.TURN_MPC_JERK_FACTOR (kova_launchaccelpush2_1205, janpoo 2026-12-05 18:40 '2.B') is the MPC factor of before
  (long_mpc.get_jerk_factor) from the first turn frame until the state is done (LaunchRuntime.leaving_turn_now), so a turn until
  then is that of the tables of before on every level, also behind a lead; afterwards MPC_JERK_FACTOR, without a step.

KOVA: MPC 가속 변화 무게 1~4칸 0.3 / 0.8 / 0.85 / 0.9(모르는 성향은 2칸), 회전에서 나올 때는 출발 표와 따로 지금 값.
회전 첫 프레임부터 회전 뒤 풀릴 때까지는 MPC 무게도 지금 값(0.5 / 1.0 / 1.0 / 1.0), 앞차가 있어도 옛 표와 프레임마다 같다.
"""
import numpy as np
import pytest

from openpilot.cereal import log
from openpilot.common.realtime import DT_MDL
import openpilot.kovapilot.config.personality_weights as pw
import openpilot.kovapilot.bridges.launch_runtime as lr
from openpilot.kovapilot.bridges.launch_runtime import LaunchRuntime
from openpilot.kovapilot.longitudinal.launch_profile import LaunchPhase, LaunchProfile, LaunchReaction, TurnReaction, turn_accel_limit
from openpilot.kovapilot.tests.test_camera_runtime import planner_inputs
from openpilot.kovapilot.tests.test_turn_accel_planner import corner_drive, kph, make_inputs
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib import long_mpc
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import LongitudinalMpc
from openpilot.selfdrive.controls.lib.longitudinal_planner import J_CRUISE_BP, J_CRUISE_VALS, LongitudinalPlanner
from opendbc.car.structs import car

P = log.LongitudinalPersonality
LEVELS = (P.aggressive, P.standard, P.relaxed, P.moreRelaxed)
DT_NS = int(DT_MDL * 1e9)
OLD_LAUNCH = {P.aggressive: LaunchReaction(0, None, None, None, 2.0), P.standard: LaunchReaction(0, None, None, 1.6, 1.6),
              P.relaxed: LaunchReaction(300_000_000, 300_000_000, 0.4, 1.0, 1.2),
              P.moreRelaxed: LaunchReaction(600_000_000, 650_000_000, 0.3, 0.6, 0.9)}
OLD_CRUISE = {P.aggressive: (-0.8, 2.0, 2.0), P.standard: (-0.5, 2.0, 2.0), P.relaxed: (-0.4, 1.2, 0.8), P.moreRelaxed: (-0.3, 0.9, 0.6)}


def test_mpc_jerk_factor_table():
  assert pw.MPC_JERK_FACTOR == {P.aggressive: 0.3, P.standard: 0.8, P.relaxed: 0.85, P.moreRelaxed: 0.9}
  for level in LEVELS:
    assert pw.mpc_jerk_factor(level) == pw.MPC_JERK_FACTOR[level]
  for value in (None, 7, -1, True, "relaxed", 2.0):  # unknown or missing: standard
    assert pw.mpc_jerk_factor(value) == 0.8
  reader = log.SelfdriveState.new_message(personality="moreRelaxed").as_reader()
  assert pw.mpc_jerk_factor(reader.personality) == 0.9
  # long_mpc itself is not changed (its factors are those of before)
  assert [long_mpc.get_jerk_factor(level) for level in LEVELS] == [0.5, 1.0, 1.0, 1.0]


def given_weights(monkeypatch, planner, sm):
  calls = []
  original = LongitudinalMpc.set_cost_weights

  def spy(self, cost_weights, constraint_cost_weights):
    calls.append((list(cost_weights), list(constraint_cost_weights)))
    return original(self, cost_weights, constraint_cost_weights)

  monkeypatch.setattr(LongitudinalMpc, "set_cost_weights", spy)
  planner.update(sm, now_ns=1_000_000_000)
  monkeypatch.setattr(LongitudinalMpc, "set_cost_weights", original)
  return calls


def set_weights_formula(monkeypatch, mpc, factor, prev_accel_constraint):
  """What LongitudinalMpc.set_weights gives set_cost_weights with this factor in place of get_jerk_factor."""
  calls = []
  monkeypatch.setattr(long_mpc, "get_jerk_factor", lambda personality=None: factor)
  monkeypatch.setattr(mpc, "set_cost_weights", lambda w, c: calls.append((list(w), list(c))))
  mpc.set_weights(prev_accel_constraint)
  monkeypatch.undo()
  return calls[0]


@pytest.mark.parametrize("level", LEVELS)
@pytest.mark.parametrize("standstill", (False, True))
def test_planner_gives_the_mpc_the_level_weights(level, standstill, monkeypatch):
  cp = car.CarParams.new_message(openpilotLongitudinalControl=True, pcmCruise=False, longitudinalActuatorDelay=0.2)
  v = 0.0 if standstill else 10.0
  planner = LongitudinalPlanner(cp, init_v=v)
  sm = planner_inputs(vEgo=v, vCruise=60.0, standstill=standstill, gearShifter="drive")
  sm["selfdriveState"].personality = level
  calls = given_weights(monkeypatch, planner, sm)
  assert len(calls) == 1
  # the same six cost weights and four constraint weights as set_weights, the factor from the table (no change cost standing)
  expected = set_weights_formula(monkeypatch, LongitudinalMpc(), pw.MPC_JERK_FACTOR[level], not standstill)
  assert calls[0] == expected
  factor = pw.MPC_JERK_FACTOR[level]
  assert calls[0][0][4] == pytest.approx(0.0 if standstill else factor * long_mpc.A_CHANGE_COST)
  assert calls[0][0][5] == pytest.approx(factor * long_mpc.J_EGO_COST)
  assert calls[0][1] == [long_mpc.LIMIT_COST, long_mpc.LIMIT_COST, long_mpc.LIMIT_COST, long_mpc.DANGER_ZONE_COST]


def test_weights_follow_a_personality_change(monkeypatch):
  cp = car.CarParams.new_message(openpilotLongitudinalControl=True, pcmCruise=False, longitudinalActuatorDelay=0.2)
  planner = LongitudinalPlanner(cp, init_v=10.0)
  sm = planner_inputs(vEgo=10.0, vCruise=60.0, standstill=False, gearShifter="drive")
  for level in (P.moreRelaxed, P.aggressive, P.relaxed, P.standard):
    sm["selfdriveState"].personality = level
    (cost, _), = given_weights(monkeypatch, planner, sm)
    assert cost[5] == pytest.approx(pw.MPC_JERK_FACTOR[level] * long_mpc.J_EGO_COST)
  runtime = LaunchRuntime()
  for level in (P.moreRelaxed, P.standard):  # the launch state takes the new level with its turn part
    runtime.select(level)
    assert runtime.profile.reaction == pw.LAUNCH_PROFILE[level] and runtime.profile.reaction.turn == pw.TURN_PROFILE[level]


def test_turn_table_is_the_launch_table_of_before_and_apart():
  assert pw.TURN_PROFILE == {P.aggressive: TurnReaction(None, 2.0), P.standard: TurnReaction(1.6, 1.6),
                             P.relaxed: TurnReaction(1.0, 1.2), P.moreRelaxed: TurnReaction(0.6, 0.9)}
  for level in LEVELS:
    assert pw.LAUNCH_PROFILE[level].turn == pw.TURN_PROFILE[level] == TurnReaction(OLD_LAUNCH[level].jerk, OLD_LAUNCH[level].accel_cap)
  assert {k: tuple(v) for k, v in pw.TURN_CRUISE_ACCEL_LIMITS.items()} == OLD_CRUISE
  # in a turn and until it is done the cruise limits of before, otherwise the raised ones (levels 3 and 4)
  for level, kph_now in ((P.relaxed, 30.0), (P.relaxed, 60.0), (P.moreRelaxed, 30.0), (P.moreRelaxed, 90.0)):
    low, high = OLD_CRUISE[level][1:]
    old_cap = float(np.interp(kph(kph_now), pw.CRUISE_ACCEL_MAX_BP, (low, high)))
    assert pw.turn_cruise_accel_limits(level, kph(kph_now)) == pytest.approx((OLD_CRUISE[level][0], old_cap))
    assert pw.cruise_accel_limits(level, kph(kph_now))[1] > old_cap + 0.05
  for level in (P.aggressive, P.standard):
    assert pw.turn_cruise_accel_limits(level, 15.0) == pw.cruise_accel_limits(level, 15.0)


def drive(profile, i, *, v, radius=None, target=2.0, prev=2.0, standing=False):
  curvature = 0.0 if radius is None else 1.0 / radius
  return profile.constrain(None, allowed=True, standing=standing, v_ego=v, should_stop=False, target_accel=target,
                           previous_accel=prev, now_ns=1_000_000_000 + i * DT_NS, dt=DT_MDL,
                           lat_accel=v * v * curvature, curvature=curvature)


@pytest.mark.parametrize("level", (P.standard, P.relaxed, P.moreRelaxed))
def test_a_turn_uses_the_turn_part_and_a_launch_the_launch_part(level):
  r = pw.LAUNCH_PROFILE[level]
  assert (r.jerk, r.accel_cap) != (r.turn.jerk, r.turn.accel_cap)
  # a turn while driving (12 km/h, 20 m): the turn rise and cap, frame for frame as the launch table of before
  outs = {}
  for name, reaction in (("now", r), ("before", OLD_LAUNCH[level])):
    profile, prev, outs[name] = LaunchProfile(reaction), 0.0, []
    for i in range(80):
      prev, _ = drive(profile, i, v=kph(12), radius=20, prev=prev)
      outs[name].append(prev)
    assert profile.phase == LaunchPhase.turn and profile.after_turn
  assert outs["now"] == outs["before"]
  assert outs["now"][0] == pytest.approx(r.turn.jerk * DT_MDL)
  assert max(outs["now"]) == pytest.approx(min(r.turn.accel_cap, turn_accel_limit(kph(12) ** 2 / 20)))
  # a straight launch from a standstill: the launch rise and cap
  profile = LaunchProfile(r)
  i = 0
  while drive(profile, i, v=0.0, standing=True, target=1.0, prev=0.0) == (0.0, True):
    i += 1
  prev, launch = 0.0, []
  for k in range(100):
    prev, stop = drive(profile, i + 1 + k, v=0.0 if k == 0 else 0.5, standing=k == 0, prev=prev)
    launch.append((prev, stop))
  assert not profile.after_turn
  # kova_standrelease_1208 (janpoo 2026-12-08 12:43:25 '1. A'): the standing frame waits (the target as it comes in, the stop request);
  # moving on at 0.5 m/s lets go, rising from where the stop first went off (0)
  assert launch[0] == (2.0, True)
  launch = [a for a, _ in launch[1:]]
  assert np.diff([0.0] + launch).max() == pytest.approx(r.jerk * DT_MDL)
  assert max(launch) == pytest.approx(r.accel_cap)


@pytest.mark.parametrize("level", LEVELS)
def test_leaving_a_turn_in_the_planner_is_as_with_the_tables_of_before(level, monkeypatch):
  # the 15 m turn of test_turn_accel_planner: up to 40 km/h (the state ends there) the plan is that of the launch and cruise tables
  # of before (the MPC weights are the same in both drives)
  now = corner_drive(level, seconds=16.0)
  with monkeypatch.context() as m:
    m.setattr(pw, "LAUNCH_PROFILE", dict(OLD_LAUNCH))
    m.setattr(lr, "LAUNCH_PROFILE", pw.LAUNCH_PROFILE)
    m.setattr(pw, "CRUISE_ACCEL_LIMITS", {k: pw.CruiseAccelLimits(*v) for k, v in OLD_CRUISE.items()})
    before = corner_drive(level, seconds=16.0)
  below = next(i for i, row in enumerate(before) if row[1] >= kph(40))
  assert now[:below] == before[:below]


@pytest.mark.parametrize("level", (P.relaxed, P.moreRelaxed))
def test_after_the_turn_is_done_the_raised_cruise_cap_within_the_cruise_jerk(level):
  rows = corner_drive(level, seconds=16.0)
  start = next(i for i, row in enumerate(rows) if row[1] >= kph(40))
  after = rows[start:]
  for (_, _, a0, _, _), (_, v1, a1, _, _) in zip(after, after[1:], strict=False):
    assert a1 - a0 <= float(np.interp(v1, J_CRUISE_BP, J_CRUISE_VALS)) * DT_MDL + 1e-6  # no step at the end
  low, high = OLD_CRUISE[level][1:]
  assert any(a > float(np.interp(v, pw.CRUISE_ACCEL_MAX_BP, (low, high))) + 0.05 for _, v, a, _, _ in after if v < kph(60))


# ---- kova_launchaccelpush2_1205 (janpoo 2026-12-05 18:40 '2.B'): the MPC weight of before from a turn on until the state is done
OLD_JF = {P.aggressive: 0.5, P.standard: 1.0, P.relaxed: 1.0, P.moreRelaxed: 1.0}


def lead_braking(t):
  # test_turn_accel_planner.test_planner_lead_braking_in_the_turn_still_wins: 20 m ahead at 15 km/h, 1 s later 1.5 m/s^2 to a stop
  v_lead = max(0.0, kph(15) - 1.5 * max(0.0, t - 1.0))
  t_stop = 1.0 + kph(15) / 1.5
  x = 20.0 + kph(15) * min(t, 1.0) + (kph(15) * (min(t, t_stop) - 1.0) - 0.75 * (min(t, t_stop) - 1.0) ** 2 if t > 1.0 else 0.0)
  return x, v_lead


def lead_going(t):
  # 15 m ahead at 15 km/h, 1 s later away at 1.0 m/s^2 up to 60 km/h: followed through the turn and past 40 km/h
  v0, v_end, t_go = kph(15), kph(60), 1.0
  t_end = t_go + (v_end - v0) / 1.0
  tt = min(max(t - t_go, 0.0), t_end - t_go)
  return 15.0 + v0 * min(t, t_go) + v0 * tt + 0.5 * tt * tt + v_end * max(0.0, t - t_end), v0 + tt


def drive_with_weights(level, monkeypatch, **kw):
  """corner_drive with the MPC acceleration change factor the planner set in each update and the launch state after it."""
  frames, last = [], {}
  set_cost_weights, update = LongitudinalMpc.set_cost_weights, LongitudinalPlanner.update

  def spy_weights(self, cost_weights, constraint_cost_weights):
    last["factor"] = cost_weights[5] / long_mpc.J_EGO_COST
    return set_cost_weights(self, cost_weights, constraint_cost_weights)

  def spy_update(self, sm, **kwargs):
    last.clear()
    update(self, sm, **kwargs)
    frames.append((last.get("factor"), kwargs["launch"].leaving_turn))

  with monkeypatch.context() as m:
    m.setattr(LongitudinalMpc, "set_cost_weights", spy_weights)
    m.setattr(LongitudinalPlanner, "update", spy_update)
    rows = corner_drive(level, **kw)
  assert len(frames) == len(rows)
  return rows, [f for f, _ in frames], [s for _, s in frames]


def test_turn_mpc_jerk_factor_table():
  assert pw.TURN_MPC_JERK_FACTOR == OLD_JF
  assert [pw.turn_mpc_jerk_factor(level) for level in LEVELS] == [long_mpc.get_jerk_factor(level) for level in LEVELS]
  for value in (None, 7, -1, True, "relaxed", 2.0):  # unknown or missing: standard
    assert pw.turn_mpc_jerk_factor(value) == 1.0


def test_leaving_turn_now_counts_the_first_turn_frame():
  now = 1_000_000_000
  runtime = LaunchRuntime()
  runtime.select(P.relaxed)
  sm = make_inputs(kph(15))
  sm.logMonoTime.update(dict.fromkeys(sm, now))
  sm["controlsState"].curvature = 1.0 / 15.0
  assert not runtime.leaving_turn
  assert runtime.leaving_turn_now(sm, now_ns=now, reset_state=False)  # this frame enters the turn (constrain runs after the MPC)
  assert not runtime.leaving_turn_now(sm, now_ns=now, reset_state=True)  # the launch state is not allowed: no turn
  sm["carState"].gasPressed = True
  assert not runtime.leaving_turn_now(sm, now_ns=now, reset_state=False)
  sm["carState"].gasPressed = False
  sm["carState"].vEgo, sm["carState"].standstill = 0.0, True  # standing with the wheel turned: a launch, not a turn
  assert not runtime.leaving_turn_now(sm, now_ns=now, reset_state=False)
  sm["carState"].vEgo, sm["carState"].standstill = kph(15), False
  sm["controlsState"].curvature = 1.0 / 200.0  # straight
  assert not runtime.leaving_turn_now(sm, now_ns=now, reset_state=False)
  sm["controlsState"].curvature = 1.0 / 15.0
  runtime.constrain(sm, now_ns=now, reset_state=False, should_stop=False, target_accel=1.0, previous_accel=0.0, dt=DT_MDL)
  assert runtime.leaving_turn  # in the turn now: also on straight frames until the state is done
  sm["controlsState"].curvature = 0.0
  sm.logMonoTime.update(dict.fromkeys(sm, now + DT_NS))
  assert runtime.leaving_turn_now(sm, now_ns=now + DT_NS, reset_state=False)


@pytest.mark.parametrize("level", LEVELS)
def test_planner_mpc_weight_of_before_from_the_turn_until_done(level, monkeypatch):
  # the 15 m turn from the first frame, straight after 3 s: the factor of before from the first turn frame until the state is done
  # at 40 km/h (that frame included, it is set before the state ends), the level's factor after it
  rows, factors, states = drive_with_weights(level, monkeypatch, seconds=16.0)
  done = states.index(False)
  assert rows[0][3] and all(states[:done]) and not any(states[done:]) and rows[done][1] >= kph(40)
  assert factors[:done + 1] == [pw.TURN_MPC_JERK_FACTOR[level]] * (done + 1)
  assert factors[done + 1:] == [pw.MPC_JERK_FACTOR[level]] * (len(factors) - done - 1) and len(factors) > done + 1


@pytest.mark.parametrize("level", LEVELS)
def test_planner_mpc_weight_out_of_a_turn_is_the_level_one(level, monkeypatch):
  rows, factors, states = drive_with_weights(level, monkeypatch, radius=None, seconds=6.0)
  assert not any(states) and factors == [pw.MPC_JERK_FACTOR[level]] * len(rows)


def tables_of_before(m):
  """The launch, cruise and MPC weight tables of before kova_launchaccel_1205 (4a7506404): the turn tables are those already."""
  m.setattr(pw, "LAUNCH_PROFILE", dict(OLD_LAUNCH))
  m.setattr(lr, "LAUNCH_PROFILE", pw.LAUNCH_PROFILE)
  m.setattr(pw, "CRUISE_ACCEL_LIMITS", {k: pw.CruiseAccelLimits(*v) for k, v in OLD_CRUISE.items()})
  m.setattr(pw, "MPC_JERK_FACTOR", dict(OLD_JF))


@pytest.mark.parametrize("level", LEVELS)
@pytest.mark.parametrize("lead", (None, lead_braking, lead_going), ids=("no_lead", "lead_braking", "lead_going"))
def test_planner_turn_until_done_is_as_with_all_tables_of_before(level, lead, monkeypatch):
  # every level, also behind a lead braking in the turn or driving away through it: from the first turn frame until the state is done
  # (40 km/h, or the standstill behind the braking lead) the plan, the stop request and the speed are those of the tables of before
  seconds = 12.0 if lead is lead_braking else 16.0
  rows, _, states = drive_with_weights(level, monkeypatch, seconds=seconds, lead=lead)
  done = states.index(False)
  assert rows[0][3] and all(states[:done]) and done > 60
  with monkeypatch.context() as m:
    tables_of_before(m)
    before = corner_drive(level, seconds=seconds, lead=lead)
  assert rows[:done + 1] == before[:done + 1]
  if lead is lead_braking:
    assert rows[done][1] < 0.01  # it ended standing behind the lead
  else:
    assert rows[done][1] >= kph(40)


@pytest.mark.parametrize("level", LEVELS)
@pytest.mark.parametrize("lead", (None, lead_going), ids=("no_lead", "lead_going"))
def test_no_step_when_the_mpc_weight_changes_back(level, lead, monkeypatch):
  # the frame after the state is done the MPC takes the level's factor again: the plan rises at most at the cruise jerk limit
  # around it (no step), also while the lead MPC follows a lead driving away
  rows, factors, states = drive_with_weights(level, monkeypatch, seconds=16.0, lead=lead)
  done = states.index(False)
  assert factors[done] == pw.TURN_MPC_JERK_FACTOR[level] and factors[done + 1] == pw.MPC_JERK_FACTOR[level]
  for (_, _, a0, _, _), (_, v1, a1, _, _) in zip(rows[done - 5:done + 20], rows[done - 4:done + 21], strict=True):
    assert a1 - a0 <= float(np.interp(v1, J_CRUISE_BP, J_CRUISE_VALS)) * DT_MDL + 1e-6
