"""kova_creephold_1208 (janpoo 2026-12-08 20:18:58 'the car nearly stopped at the light and crept on', 20:46:21 'A', 21:26:51 'A' =
approved with decision 1 A): stopping, rolling under 2 km/h (CREEP_HOLD_SPEED) after 2 km/h or more, the stop that comes in, once on, is
held until it has stayed off for the reaction's stand_release_confirm_ns (0.5 s, levels 1-4); one clock with the standing release;
launching, 2 km/h or more and not allowed are as before. The log 000007f2 2026-12-08 20:15:29.6-30.8 (tmp/creep_1208): the model's stop
on 0.44 s, off 0.15 s, on 0.59 s, then off at 0.29-0.31 m/s; the stop request went off each time and the car crept 1.1 m.
KOVA: 시속 2 넘게 달리다 세우는 중 시속 2 밑에서 '서라'가 한 번 켜지면 0.5초 넘게 이어서 꺼져야 놓음(그동안 목표 그대로·서라 참),
서 있을 때 0.5초와 같은 시계, 출발하는 중·시속 2 이상·출발 상태 꺼짐은 그대로. 시험 이름의 번호 = 과제문 차례."""
import dataclasses
import hashlib
import random

import pytest
from opendbc.car.structs import car

import openpilot.kovapilot.longitudinal.launch_profile as lp
from openpilot.common.realtime import DT_MDL
from openpilot.kovapilot.bridges.launch_runtime import LaunchRuntime
from openpilot.kovapilot.config.personality_weights import LAUNCH_PROFILE
from openpilot.kovapilot.longitudinal.launch_profile import CREEP_HOLD_SPEED, LaunchProfile
from openpilot.kovapilot.tests.test_camera_runtime import planner_inputs
from openpilot.kovapilot.tests.test_launch_profile import LEVELS, Inputs
from openpilot.selfdrive.controls.lib.longitudinal_planner import LongitudinalPlanner

DT_NS = int(DT_MDL * 1e9)
T0 = 1_000_000_000
WAIT = 10  # 0.5 s at 20 Hz
# The log 000007f2 20:15:29.63-30.82 at 20 Hz: on 0.44 s, off 0.15 s, on 0.59 s, then off (9, 3, 12 frames)
SCENE = ((True, 9), (False, 3), (True, 12))


def step(profile, i, *, target=-0.15, stop=False, standing=False, v=0.3, prev=0.0, allowed=True):
  return profile.constrain(None, allowed=allowed, standing=standing, v_ego=v, should_stop=stop, target_accel=target,
                           previous_accel=prev, now_ns=T0 + i * DT_NS, dt=DT_MDL)


def run(reaction, frames):
  """frames: step keywords per frame; the output feeds back as the next previous_accel (as the planner's a_prev)."""
  profile, prev, outs = LaunchProfile(reaction), 0.0, []
  for i, f in enumerate(frames):
    out = step(profile, i, prev=prev, **f)
    outs.append(out)
    prev = out[0]
  return outs


def as_base(monkeypatch):
  """The launch state of before (d2cf800bc): with the creep hold speed at -inf no frame is ever under it (test_12 pins this)."""
  monkeypatch.setattr(lp, "CREEP_HOLD_SPEED", float("-inf"))


def zeroed(level):
  return dataclasses.replace(LAUNCH_PROFILE[level], stand_release_confirm_ns=0)


def frames_of(n, **kw):
  return [dict(kw) for _ in range(n)]


def stopping(**kw):
  """2 km/h or more, then slowing to 0.3 m/s without a stop (armed, nothing held yet)."""
  return frames_of(10, v=2.0, target=-1.0, **kw) + [dict(v=v, target=-0.6, **kw) for v in (1.0, 0.8, 0.6, 0.5, 0.4, 0.35)]


def scene(after=30, v=0.3):
  out = []
  for on, n in SCENE:
    out += frames_of(n, stop=on, v=v, target=-0.2)
  return out + frames_of(after, v=v, target=-0.12)


def creep_stops(frames, stops):
  """The rule on rolling frames (not standing), written apart from the code: `stops` (as before) with the held frames on."""
  armed = holding = False
  off_since = None
  out = []
  for i, (f, s) in enumerate(zip(frames, stops, strict=True)):
    assert not f.get("standing", False)
    v, on = f.get("v", 0.3), f.get("stop", False)
    if not f.get("allowed", True):
      armed = holding = False
      off_since = None
      out.append(s)
      continue
    if v >= 2.0 / 3.6:
      armed, holding, off_since = True, False, None
      out.append(s)
      continue
    if not holding and armed and on:
      holding = True
    if not holding:
      out.append(s)
    elif on:
      off_since = None
      out.append(True)
    else:
      off_since = i if off_since is None else off_since
      if i - off_since < WAIT:
        out.append(True)
      else:
        holding = armed = False
        off_since = None
        out.append(s)
  return out


def test_00_the_speed_is_2_kmh_and_the_wait_is_the_table_one():
  assert CREEP_HOLD_SPEED == pytest.approx(2.0 / 3.6) and LEVELS
  assert all(LAUNCH_PROFILE[level].stand_release_confirm_ns == 500_000_000 for level in LEVELS)  # 11: levels 1-4, 0.5 s


@pytest.mark.parametrize("level", LEVELS)
def test_01_the_scene_keeps_the_stop_on_until_half_a_second_after_the_last_off(level, monkeypatch):
  frames = stopping() + scene()
  outs = run(LAUNCH_PROFILE[level], frames)
  first, last_off = 16, 16 + 9 + 3 + 12
  assert [s for _, s in outs[first:last_off + WAIT]] == [True] * (last_off + WAIT - first)  # no break 29.63-31.32
  assert outs[last_off + WAIT] == (frames[last_off + WAIT]["target"], False)  # the frame 0.5 s after the last off lets go
  assert all(not s for _, s in outs[last_off + WAIT:])
  assert [a for a, _ in outs] == [f["target"] for f in frames]  # the target as it comes in, every frame
  as_base(monkeypatch)
  base = run(LAUNCH_PROFILE[level], frames)
  assert [s for _, s in base[first:last_off]] == [True] * 9 + [False] * 3 + [True] * 12  # before: off again and again
  assert not base[last_off][1]
  assert [s for _, s in outs] == creep_stops(frames, [s for _, s in base])


@pytest.mark.parametrize("level", LEVELS)
def test_02_off_for_0_45_s_does_not_let_go(level):
  frames = stopping() + frames_of(3, stop=True) + frames_of(9) + frames_of(5, stop=True)
  assert all(s for _, s in run(LAUNCH_PROFILE[level], frames)[16:])


@pytest.mark.parametrize("level", LEVELS)
def test_03_on_again_starts_the_wait_over(level):
  frames = stopping() + frames_of(3, stop=True) + frames_of(6) + frames_of(1, stop=True) + frames_of(WAIT + 2)
  outs = run(LAUNCH_PROFILE[level], frames)
  off = 16 + 3 + 6 + 1
  assert all(s for _, s in outs[16:off + WAIT]) and not outs[off + WAIT][1]


@pytest.mark.parametrize("level", LEVELS)
def test_04_standing_while_held_counts_on_one_clock(level):
  k = 16 + 5
  frames = stopping() + frames_of(5, stop=True, target=-0.2) + frames_of(3, target=0.8, v=0.2)
  frames += frames_of(20, target=0.8, v=0.0, standing=True)
  outs = run(LAUNCH_PROFILE[level], frames)
  assert outs[16:k + WAIT] == [(-0.2, True)] * 5 + [(0.8, True)] * WAIT  # held, the target as it comes in
  assert outs[k + WAIT] != (0.8, True)  # 0.5 s after it first went off (rolling), no second wait from the standstill
  # the frame that lets go and after: the standing release of a stop that went off at k (rising from there)
  stand = frames_of(k, stop=True, target=-0.2, v=0.0, standing=True) + frames_of(23, target=0.8, v=0.0, standing=True)
  ref = run(LAUNCH_PROFILE[level], stand)
  assert ref[k:k + WAIT] == [(0.8, True)] * WAIT
  assert outs[k + WAIT:] == ref[k + WAIT:len(outs)]


@pytest.mark.parametrize("level", LEVELS)
def test_05_the_standstill_flag_flickering_while_held_neither_ends_nor_restarts_it(level, monkeypatch):
  k = 16 + 5
  frames = stopping() + frames_of(5, stop=True) + frames_of(2, v=0.05) + frames_of(2, v=0.0, standing=True) + frames_of(12, v=0.05)
  outs = run(LAUNCH_PROFILE[level], frames)
  assert all(s for _, s in outs[16:k + WAIT]) and not outs[k + WAIT][1]
  as_base(monkeypatch)
  assert not run(LAUNCH_PROFILE[level], frames)[k][1]  # before: let go at once


@pytest.mark.parametrize("level", LEVELS)
def test_06_2_kmh_or_more_is_as_before(level, monkeypatch):
  rng = random.Random(6 + int(level))
  fast = [{"target": rng.uniform(-2.0, 2.0), "stop": rng.random() < 0.3, "v": rng.choice((0.56, 1.0, 5.0, 20.0))} for _ in range(2000)]
  # a hold under way ends in the frame the car reaches 2 km/h: as before from there
  held = stopping() + frames_of(3, stop=True) + frames_of(4) + frames_of(6, v=0.6, target=0.3)
  outs = run(LAUNCH_PROFILE[level], fast), run(LAUNCH_PROFILE[level], held)
  assert all(s for _, s in outs[1][16:23]) and outs[1][23:] == [(0.3, False)] * 6
  as_base(monkeypatch)
  assert outs[0] == run(LAUNCH_PROFILE[level], fast)
  assert outs[1][23:] == run(LAUNCH_PROFILE[level], held)[23:]


def launch(level, flicker_at=None):
  """Standing with the stop, off (the standing release, 0.5 s), rolling under 2 km/h with a 0.05 s stop."""
  frames = frames_of(10, stop=True, v=0.0, standing=True, target=-0.2) + frames_of(WAIT + 2, v=0.0, standing=True, target=0.8)
  frames += [{"v": min(0.5, 0.05 * n), "target": 0.8, "stop": n == flicker_at} for n in range(1, 30)]
  return frames


@pytest.mark.parametrize("level", LEVELS)
def test_07_launching_is_as_before(level, monkeypatch):
  frames = launch(level, flicker_at=8)
  outs = run(LAUNCH_PROFILE[level], frames)
  i = 10 + WAIT + 2 + 7
  assert outs[i][1] and not outs[i + 1][1]  # the 0.05 s stop only in its frame (decision 1 A)
  as_base(monkeypatch)
  assert outs == run(LAUNCH_PROFILE[level], frames)


@pytest.mark.parametrize("level", LEVELS)
def test_08_rolling_without_2_kmh_since_is_as_before(level, monkeypatch):
  rng = random.Random(8 + int(level))
  frames = [{"target": rng.uniform(-1.0, 1.0), "stop": rng.random() < 0.3, "v": rng.choice((0.05, 0.2, 0.3, 0.4, 0.5))}
            for _ in range(2000)]
  outs = run(LAUNCH_PROFILE[level], frames)
  as_base(monkeypatch)
  assert outs == run(LAUNCH_PROFILE[level], frames)


@pytest.mark.parametrize("level", LEVELS)
def test_09_not_allowed_is_as_before_and_disarms(level, monkeypatch):
  frames = stopping() + frames_of(3, stop=True) + frames_of(2) + frames_of(1, allowed=False) + frames_of(4) + frames_of(1, stop=True)
  frames += frames_of(5) + stopping() + frames_of(1, stop=True) + frames_of(4)
  outs = run(LAUNCH_PROFILE[level], frames)
  assert outs[21] == (-0.15, False)  # not allowed: as it comes in
  assert [s for _, s in outs[22:32]] == [False] * 4 + [True] + [False] * 5  # disarmed: no hold until 2 km/h again
  assert all(s for _, s in outs[48:53])  # 2 km/h again: holds again
  as_base(monkeypatch)
  base = run(LAUNCH_PROFILE[level], frames)
  assert outs[:21] == [(a, s or i >= 16) for i, (a, s) in enumerate(base[:21])] and outs[21:32] == base[21:32]


@pytest.mark.parametrize("level", LEVELS)
def test_10_the_target_passes_while_held(level):
  rng = random.Random(10 + int(level))
  targets = [rng.uniform(-2.0, 2.0) for _ in range(WAIT)]
  outs = run(LAUNCH_PROFILE[level], stopping() + frames_of(2, stop=True, target=-0.3) + [{"target": t} for t in targets])
  assert outs[18:] == [(t, True) for t in targets]  # only the stop changes, never the target


@pytest.mark.parametrize("level", LEVELS)
def test_11_each_level_waits_half_a_second(level):
  frames = stopping() + frames_of(2, stop=True) + frames_of(WAIT + 1)
  outs = run(LAUNCH_PROFILE[level], frames)
  assert [s for _, s in outs[18:]] == [True] * WAIT + [False]


def mixed_frames(seed, n=3000):
  """Many ways at once (also used for the hashes of d2cf800bc below): standing and rolling at every speed of the rule, the stop
  flickering, short not-allowed gaps; written so that the frames do not depend on the code under test."""
  rng = random.Random(seed)
  speeds = (-0.2, -0.05, 0.0, 0.05, 0.2, 0.29, 0.31, 0.45, 0.55, 0.6, 1.0, 2.0, 8.0)
  out, v, stop = [], 0.0, False
  for _ in range(n):
    if rng.random() < 0.08:
      v = rng.choice(speeds)
    if rng.random() < 0.2:
      stop = not stop
    standing = abs(v) < 0.1 and rng.random() < 0.8
    out.append({"target": round(rng.uniform(-2.5, 2.0), 3), "stop": stop, "standing": standing, "v": v, "allowed": rng.random() > 0.02})
  return out


def digest(outs):
  return hashlib.sha256(repr(outs).encode()).hexdigest()[:16]


# d2cf800bc launch_profile.py run on mixed_frames(seed) per level (tmp/creephold_1208 scripts/base_hash_ch.py, the base copy):
# with stand_release_confirm_ns 0 and with the table as it is.
BASE_ZERO = {0: "694f17cbee4b7977", 1: "2644e448857208a7", 2: "300c8dab7331c1ff", 3: "8b95acc8fa0a6105"}
BASE_TABLE = {0: "28eff35af738de39", 1: "3617cf1f43015179", 2: "e0fdb5f6ee1a2271", 3: "01ce9672a5d60337"}


@pytest.mark.parametrize("level", LEVELS)
def test_12_a_confirm_of_0_is_byte_for_byte_d2cf800bc(level, monkeypatch):
  frames = mixed_frames(1208 + int(level))
  assert digest(run(zeroed(level), frames)) == BASE_ZERO[int(level)]
  table = run(LAUNCH_PROFILE[level], frames)
  as_base(monkeypatch)  # and the reference the tests above use is d2cf800bc with the table
  assert digest(run(LAUNCH_PROFILE[level], frames)) == BASE_TABLE[int(level)]
  assert digest(table) != BASE_TABLE[int(level)]  # the creep hold does change these frames


@pytest.mark.parametrize("level", LEVELS)
def test_13_rolling_back_keeps_the_stop_on(level):
  frames = stopping() + frames_of(3, stop=True, v=0.1) + frames_of(WAIT - 1, v=-0.1) + frames_of(2, v=-0.15, stop=True)
  assert all(s for _, s in run(LAUNCH_PROFILE[level], frames)[16:])


def planner_scene(level, monkeypatch=None):
  """Open loop through LongitudinalPlanner + LaunchRuntime: 2 m/s slowing to 0.3, then the model's stop as in the log."""
  if monkeypatch is not None:
    as_base(monkeypatch)
  cp = car.CarParams.new_message(openpilotLongitudinalControl=True, pcmCruise=False, longitudinalActuatorDelay=0.2)
  planner, runtime = LongitudinalPlanner(cp), LaunchRuntime()
  sm = Inputs(planner_inputs(vEgo=2.0, vCruise=56.0, standstill=False, gearShifter="drive"))
  sm["carControl"].enabled = True
  sm["selfdriveState"].active = True
  sm["carState"].cruiseState.enabled = True
  sm["carControl"].cruiseControl.cancel = True
  sm.valid = dict.fromkeys(sm, True)
  sm.alive = dict.fromkeys(sm, True)
  sm.logMonoTime = {}
  speeds = [2.0 - 0.1 * i for i in range(17)] + [0.3] * 60
  stops = [False] * 17 + [on for on, n in SCENE for _ in range(n)] + [False] * 36
  rows = []
  for i, (v, stop) in enumerate(zip(speeds, stops, strict=True)):
    now = T0 + i * DT_NS
    sm.logMonoTime.update(dict.fromkeys(sm, now))
    sm["selfdriveState"].personality = level
    sm["carState"].vEgo, sm["carState"].aEgo = v, -0.1
    sm["modelV2"].action.shouldStop = stop
    sm["modelV2"].action.desiredAcceleration = -0.6 if i < 17 else -0.15
    runtime.select(level)
    planner.update(sm, launch=runtime, now_ns=now)
    rows.append((float(planner.output_a_target), bool(planner.output_should_stop)))
  return rows


@pytest.mark.parametrize("level", LEVELS)
def test_14_the_planner_keeps_the_stop_request_on(level, monkeypatch):
  new = planner_scene(level)
  base = planner_scene(level, monkeypatch)
  first, last_off = 17, 17 + 9 + 3 + 12
  assert [s for _, s in base[first:last_off]] == [True] * 9 + [False] * 3 + [True] * 12 and not base[last_off][1]
  assert all(s for _, s in new[first:last_off + WAIT]) and not new[last_off + WAIT][1]
  assert [a for a, _ in new] == [a for a, _ in base]  # the plan's target the same in every frame
  assert [s for _, s in new[:first]] == [s for _, s in base[:first]] and new[last_off + WAIT:] == base[last_off + WAIT:]
