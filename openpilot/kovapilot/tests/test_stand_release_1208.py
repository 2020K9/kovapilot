"""kova_standrelease_1208 (janpoo 2026-12-08 09:24:59 'the car lurches as if to start while the lead pulls away', 10:43:14 decision 1 A,
11:17:09 approved; 12:43:25 '1. A 2. C'): standing, the launch state lets the brakes go only once the stop that comes in has stayed off
for 0.5 s (LaunchReaction.stand_release_confirm_ns), with the target as it comes in and the stop request until then; the car moving at
MOVED_SPEED while held lets go too, rising from where the stop first went off; level 1 (no rise limit) then rises at level 2's pace
(stand_release_jerk 2.0 m/s^3) until it has caught the planner up, as before from then on. The log 000007f0 2026-12-08 08:23:11 /
08:25:19: the model's wish to go wavering about the 0.1 m/s^2 stop line (0.09-0.10) let the stop go off for 0.05-0.39 s again and again.
KOVA: 서 있을 때 '서라'가 0.5초 넘게 이어서 꺼져야 브레이크를 놓음(그동안 목표 그대로·서라 참), 잡아 둔 동안 시속 1 km 넘게 움직여 놓아도
처음 꺼진 때 값에서 오름, 1칸은 놓은 뒤 2칸 빠르기로 따라잡고 그 뒤로는 그대로. 시험 이름의 번호 = 과제문 ①~⑲."""
import dataclasses
import hashlib
import random

import numpy as np
import pytest

import openpilot.kovapilot.config.personality_weights as pw
from openpilot.common.realtime import DT_MDL
from openpilot.kovapilot.bridges.launch_runtime import LaunchRuntime
from openpilot.kovapilot.config.personality_weights import LAUNCH_PROFILE
from openpilot.kovapilot.longitudinal.launch_profile import MOVED_SPEED, LaunchProfile, LeadGoInputs, LeadGoState, lead_go_event
from openpilot.kovapilot.longitudinal.lead_restart import LeadObservation
from openpilot.kovapilot.tests import test_lead_go_1207 as lg
from openpilot.kovapilot.tests.test_creep_hold_1208 import creep_stops
from openpilot.kovapilot.tests.test_launch_controlsd_cancel import runtime_inputs
from openpilot.kovapilot.tests.test_launch_profile import LEVELS, P, planner_drive

DT_NS = int(DT_MDL * 1e9)
T0 = 1_000_000_000
WAIT = 10  # 0.5 s at 20 Hz
STOPPED = {"target": -0.2, "stop": True}  # standing, the planner stops
# the log 000007f0 08:23:11 / 08:25:19 (tmp/leadlurch_1208): the stop off for these seconds, on in between
OFFS = (0.05, 0.39, 0.15, 0.10, 0.25, 0.05, 0.35)
ONS = (0.30, 0.20, 0.40, 0.30, 0.25, 0.35, 0.30)


def step(profile, i, *, target=0.8, stop=False, standing=True, v=0.0, prev=0.0, allowed=True, lead=None, lead_go=None):
  return profile.constrain(lead, allowed=allowed, standing=standing, v_ego=v, should_stop=stop, target_accel=target,
                           previous_accel=prev, now_ns=T0 + i * DT_NS, dt=DT_MDL, lead_go=lead_go)


def zeroed(level):
  """The table without the two kova_standrelease_1208 fields (0 / None): as before."""
  return dataclasses.replace(LAUNCH_PROFILE[level], stand_release_confirm_ns=0, stand_release_jerk=None)


def run(reaction, frames):
  """frames: step keywords per frame; the output feeds back as the next previous_accel (as the planner's a_prev)."""
  profile, prev, outs = LaunchProfile(reaction), 0.0, []
  for i, f in enumerate(frames):
    out = step(profile, i, prev=prev, **f)
    outs.append(out)
    prev = out[0]
  return outs


def stand(n, **kw):
  return [dict(kw) for _ in range(n)]


@pytest.mark.parametrize("level", LEVELS)
@pytest.mark.parametrize("off", [1, 8, 9])  # 0.05 s, 0.39 s (8 frames at 20 Hz), 0.45 s
def test_01_short_offs_keep_the_stop(level, off):
  frames = stand(20, **STOPPED) + stand(off, target=0.09) + stand(20, **STOPPED)
  outs = run(LAUNCH_PROFILE[level], frames)
  assert all(stop for _, stop in outs)  # never let go
  if level in (P.aggressive, P.standard):  # before: let go at once (and gripped again)
    assert not all(stop for _, stop in run(zeroed(level), frames))


@pytest.mark.parametrize("level", LEVELS)
def test_02_half_a_second_off_lets_go_in_that_frame(level):
  frames = stand(20, **STOPPED) + stand(30, target=0.8)
  outs = run(LAUNCH_PROFILE[level], frames)
  assert outs[20:20 + WAIT] == [(0.8, True)] * WAIT  # until the frame before: the target as it comes in, the stop request
  assert outs[20 + WAIT] != (0.8, True)  # the launch from that frame
  if level != P.aggressive:  # the launch of before, 0.5 s later (level 1: test_14)
    assert outs[20 + WAIT:] == run(zeroed(level), frames)[20:50 - WAIT]


@pytest.mark.parametrize("level", LEVELS)
def test_03_on_again_starts_over(level):
  frames = stand(20, **STOPPED) + stand(6, target=0.8) + stand(1, **STOPPED) + stand(6, target=0.8)
  assert all(stop for _, stop in run(LAUNCH_PROFILE[level], frames + stand(1, **STOPPED)))  # 0.3 s + on + 0.3 s: never let go
  outs = run(LAUNCH_PROFILE[level], frames + stand(WAIT, target=0.8))  # the second off goes on: 0.5 s after it began
  assert outs[27:27 + WAIT] == [(0.8, True)] * WAIT and outs[27 + WAIT] != (0.8, True)


@pytest.mark.parametrize("level", LEVELS)
def test_04_rolling_is_as_before(level):
  rng = random.Random(4 + int(level))
  frames = [{"target": rng.uniform(-2.0, 2.0), "stop": rng.random() < 0.3, "standing": False,
             "v": rng.choice((0.05, 0.2, 0.3, 1.0, 5.0))} for _ in range(2000)]
  # KOVA kova_creephold_1208 (janpoo 12/08 20:46:21 A·21:26:51 A): rolling under 2 km/h after 2 km/h or more the stop that came in is
  # held until off for 0.5 s (test_creep_hold_1208); the targets and every other stop as before. KOVA: 세우는 중 시속 2 밑만 서라 붙잡음.
  outs, base = run(LAUNCH_PROFILE[level], frames), run(zeroed(level), frames)
  assert [a for a, _ in outs] == [a for a, _ in base]
  assert [s for _, s in outs] == creep_stops(frames, [s for _, s in base])


@pytest.mark.parametrize("level", LEVELS)
def test_05_the_target_passes_while_waiting(level):
  rng = random.Random(5 + int(level))
  targets = [rng.uniform(0.01, 2.5) for _ in range(WAIT)]
  outs = run(LAUNCH_PROFILE[level], stand(5, **STOPPED) + [{"target": t} for t in targets])
  assert outs[5:] == [(t, True) for t in targets]  # never 0: the plan feeds back as the next a_prev


@pytest.mark.parametrize("level", LEVELS)
def test_06_a_target_at_or_under_zero_waits_too(level):
  frames = stand(5, **STOPPED) + stand(WAIT + 3, target=-0.05)
  outs, base = run(LAUNCH_PROFILE[level], frames), run(zeroed(level), frames)
  assert base[5:] == [(-0.05, False)] * (WAIT + 3)  # before: the stop off at once
  assert outs[5:5 + WAIT] == [(-0.05, True)] * WAIT and outs[5 + WAIT:] == [(-0.05, False)] * 3


def events(rows):
  return [(i, lead_go_event(a["lg"], b["lg"])) for i, (a, b) in enumerate(zip(rows, rows[1:], strict=False)) if lead_go_event(a["lg"], b["lg"])]


@pytest.mark.parametrize("level", LEVELS)
def test_07_following_the_lead_off_lets_go_half_a_second_later(level, monkeypatch):
  new = lg.drive(level)
  monkeypatch.setitem(pw.LAUNCH_PROFILE, level, zeroed(level))
  base = lg.drive(level)
  k = lg.first_confirmed_frame()
  # kovaLeadGo departed / following and so the alerts in the same frames
  assert [r["lg"] for r in new] == [r["lg"] for r in base] and new[k]["lg"] == LeadGoState.following
  assert events(new) == events(base) and events(new)
  off_new, off_base = lg.first(new, lambda r: not r["stop"]), lg.first(base, lambda r: not r["stop"])
  assert k <= off_base and off_new == off_base + WAIT
  assert all(r["stop"] for r in new[:off_new]) and new[:k] == base[:k]


def rt_constrain(runtime, sm, now, *, stale=False):
  sm.logMonoTime.update(dict.fromkeys(sm, now))
  if stale:
    sm.logMonoTime["carState"] = now - 600_000_000  # older than 0.5 s
  return runtime.constrain(sm, now_ns=now, reset_state=False, should_stop=False, target_accel=1.0, previous_accel=0.0, dt=DT_MDL)


@pytest.mark.parametrize("change", ("disengaged", "inactive", "long_inactive", "brake", "gas", "neutral", "force_decel", "stale"))
def test_08_not_allowed_ends_the_wait_at_once(change):
  runtime = LaunchRuntime()
  runtime.select(P.moreRelaxed)
  sm = runtime_inputs()
  now = T0
  for _ in range(WAIT // 2):  # standing, the stop off for 0.25 s: held
    assert rt_constrain(runtime, sm, now) == (1.0, True)
    now += DT_NS
  if change == "disengaged":
    sm["carControl"].enabled = False
  elif change == "inactive":
    sm["selfdriveState"].active = False
  elif change == "long_inactive":
    sm["carControl"].longActive = False
  elif change == "brake":
    sm["carState"].brakePressed = True
  elif change == "gas":
    sm["carState"].gasPressed = True
  elif change == "neutral":
    sm["carState"].gearShifter = "neutral"
  elif change == "force_decel":
    sm["controlsState"].forceDecel = True
  assert rt_constrain(runtime, sm, now, stale=change == "stale") == (1.0, False)  # as the planner says


@pytest.mark.parametrize("level", LEVELS)
def test_08_not_allowed_and_stock_longitudinal_are_as_before(level):
  rng = random.Random(8 + int(level))
  frames = [{"target": rng.uniform(-2.0, 2.0), "stop": rng.random() < 0.3, "standing": rng.random() < 0.5, "allowed": False}
            for _ in range(500)]
  assert run(LAUNCH_PROFILE[level], frames) == run(zeroed(level), frames) == [(f["target"], f["stop"]) for f in frames]
  assert planner_drive(level, pcm=True) == planner_drive(level, pcm=True, launch=False)  # PCM cruise (stock SCC): no launch state


def test_09_every_level_waits_half_a_second():
  assert {level: LAUNCH_PROFILE[level].stand_release_confirm_ns for level in LEVELS} == dict.fromkeys(LEVELS, 500_000_000)
  for level in LEVELS:
    outs = run(LAUNCH_PROFILE[level], stand(20, **STOPPED) + stand(WAIT + 1, target=0.8))
    assert [o == (0.8, True) for o in outs[20:]] == [True] * WAIT + [False]


@pytest.mark.parametrize("level", LEVELS)
def test_10_todays_flicker_never_lets_go(level):
  rng = random.Random(10 + int(level))
  frames = stand(20, target=0.09, stop=True)
  for off, on in zip(OFFS, ONS, strict=True):  # the model's wish 0.09-0.10 about the 0.1 m/s^2 line
    frames += [{"target": rng.uniform(0.100, 0.101)} for _ in range(round(off / DT_MDL))]
    frames += [{"target": rng.uniform(0.090, 0.0999), "stop": True} for _ in range(round(on / DT_MDL))]
  outs = run(LAUNCH_PROFILE[level], frames)
  assert all(stop for _, stop in outs) and [a for a, _ in outs] == [f["target"] for f in frames]
  if level in (P.aggressive, P.standard):  # before: let go and gripped again (the lurch)
    base = run(zeroed(level), frames)
    assert sum(1 for a, b in zip(base, base[1:], strict=False) if a[1] and not b[1]) == len(OFFS)


@pytest.mark.parametrize("level", LEVELS)
def test_12_a_reset_or_moving_starts_it_over(level):
  r = LAUNCH_PROFILE[level]
  # a reset (not allowed, a short brake press) in the wait: from the start
  outs = run(r, stand(5, **STOPPED) + stand(6, target=0.8) + [{"target": 0.8, "allowed": False}] + stand(WAIT + 1, target=0.8))
  assert outs[11] == (0.8, False)  # not allowed: as the planner says
  assert outs[12:12 + WAIT] == [(0.8, True)] * WAIT and outs[12 + WAIT] != (0.8, True)
  # moving at MOVED_SPEED, then standing again: a new stop, from the start
  frames = stand(5, **STOPPED) + stand(WAIT + 2, target=0.8) + stand(3, target=0.8, standing=False, v=1.0) + stand(WAIT + 1, target=0.8)
  outs = run(r, frames)
  s = 5 + WAIT + 2 + 3
  assert outs[s:s + WAIT] == [(0.8, True)] * WAIT and outs[s + WAIT] != (0.8, True)


@pytest.mark.parametrize("level", (P.standard, P.relaxed, P.moreRelaxed))
def test_13_after_the_wait_the_levels_rise_and_cap(level):
  r = LAUNCH_PROFILE[level]
  launch = stand(1, target=2.0) + stand(60, target=2.0, standing=False, v=1.0)
  outs = run(r, stand(5, **STOPPED) + stand(WAIT, target=2.0) + launch)[5 + WAIT:]
  assert outs == run(zeroed(level), stand(5, **STOPPED) + launch)[5:]  # the launch of before, 0.5 s later
  rise = [a for a, _ in outs]
  assert np.diff([0.0] + rise).max() <= r.jerk * DT_MDL + 1e-9 and max(rise) == pytest.approx(r.accel_cap)


def test_14_level_1_catches_up_at_level_2s_pace():
  targets = [0.6] * 4 + [1.2] * 8 + [0.3] * 3 + [1.9] * 5 + [2.5] * 20  # the planner from the frame it lets go (also over the cap)
  frames = stand(5, **STOPPED) + stand(WAIT, target=0.6) + [{"target": t, "standing": k == 0, "v": 0.0 if k == 0 else 0.5}
                                                           for k, t in enumerate(targets)]
  one, two = run(LAUNCH_PROFILE[P.aggressive], frames), run(LAUNCH_PROFILE[P.standard], frames)
  rel = 5 + WAIT
  assert one[5:rel] == [(0.6, True)] * WAIT
  assert one[rel][0] == pytest.approx(two[rel][0], abs=1e-9) and one[rel][1] == two[rel][1]  # the first frame: level 2's
  up = next(k for k in range(rel, len(frames)) if one[k][0] == frames[k]["target"])  # caught up
  assert up > rel and one[rel:up + 1] == two[rel:up + 1]
  assert np.diff([0.0] + [a for a, _ in one[rel:up + 1]]).max() <= 0.1 + 1e-9  # 0.1 m/s^2 per 0.05 s at most
  # then the planner as it is, no rise limit (level 2 still rises), the cap 2.0
  assert [a for a, _ in one[up:]] == [min(f["target"], 2.0) for f in frames[up:]] and not any(stop for _, stop in one[up:])
  assert any(a2 < a1 for (a1, _), (a2, _) in zip(one[up:], two[up:], strict=True))


def lead_go_scene(level, frames=240):
  """The profile in the scene of test_lead_go_1207 (standing, the model stops, the lead leaves, the model path goes), the others
  at 1.0 m/s^2 until 9 s, then 1.8; per frame (target, stop, kovaLeadGo)."""
  profile, prev, rows = LaunchProfile(LAUNCH_PROFILE[level]), 0.0, []
  for i in range(frames):
    t = i * DT_MDL
    ld = lg.scene_lead(t)
    m_stop, m_a, end = lg.scene_model(t)
    others = 1.0 if t < 9.0 else 1.8
    out = step(profile, i, target=min(m_a, others), stop=True, prev=prev, lead=LeadObservation(ld["track"], ld["x"], ld["v"], T0 + i * DT_NS),
               lead_go=LeadGoInputs(m_a, m_stop, others, False, end))
    rows.append((*out, profile.lead_go_state))
    prev = out[0]
  return rows


def test_15_level_1_following_the_lead_off_catches_up_too():
  one, two = lead_go_scene(P.aggressive), lead_go_scene(P.standard)
  k = next(i for i, r in enumerate(one) if r[2] == LeadGoState.following)
  assert k == next(i for i, r in enumerate(two) if r[2] == LeadGoState.following)
  assert one[k:k + WAIT] == [(1.0, True, LeadGoState.following)] * WAIT  # the confirm: the others' target as it comes in
  rel = k + WAIT
  assert one[rel][0] == pytest.approx(two[rel][0], abs=1e-9) and one[rel][1] == two[rel][1]
  up = next(i for i in range(rel, len(one)) if one[i][0] == 1.0)
  assert np.diff([one[k - 1][0]] + [r[0] for r in one[rel:up + 1]]).max() <= 0.1 + 1e-9
  assert all(r[:2] == (1.0, False) for r in one[up:180])
  jump = 180  # 9 s: the others 1.8 at once on level 1 (no rise limit after catching up), level 2 rises
  assert one[jump][:2] == (1.8, False) and two[jump][0] < 1.8


def test_16_level_1_without_a_held_frame_is_as_before():
  # rolling (the standstill flag off, under MOVED_SPEED): no frame was held, level 1 as before (the target at once)
  frames = stand(5, target=-0.2, stop=True, standing=False, v=0.1) + stand(30, target=1.5, standing=False, v=0.2)
  outs = run(LAUNCH_PROFILE[P.aggressive], frames)
  assert outs == run(zeroed(P.aggressive), frames) and outs[5] == (1.5, False)


@pytest.mark.parametrize("level", LEVELS)
def test_17_moving_while_held_rises_from_where_the_stop_went_off(level):
  r = LAUNCH_PROFILE[level]
  assert 0.5 > MOVED_SPEED
  # held 3 frames (the target 1.5 fed back as the next previous), then the car moves at 0.5 m/s: let go from where the stop went off
  outs = run(r, stand(5, **STOPPED) + stand(3, target=1.5) + stand(10, target=1.5, standing=False, v=0.5))
  assert outs[5:8] == [(1.5, True)] * 3
  jerk = r.jerk if r.jerk is not None else r.stand_release_jerk  # level 1: its catch-up, 0.1 m/s^2 per 0.05 s
  assert 0.0 < outs[8][0] <= jerk * DT_MDL + 1e-9
  assert np.diff([0.0] + [a for a, _ in outs[8:]]).max() <= jerk * DT_MDL + 1e-9


@pytest.mark.parametrize("level", LEVELS)
def test_18_the_flag_flicker_after_letting_go_does_not_hold_again(level):
  r = LAUNCH_PROFILE[level]
  frames = stand(5, **STOPPED) + stand(WAIT + 1, target=0.8)
  frames += [{"target": 0.8, "standing": k % 2 == 1, "v": 0.0 if k % 2 else 0.05} for k in range(20)]  # under MOVED_SPEED
  outs = run(r, frames)
  assert all(o != (0.8, True) for o in outs[5 + WAIT:])  # never held again
  # over MOVED_SPEED, then standing again: a new stop, the confirm from the start
  frames += stand(3, target=0.8, standing=False, v=0.5) + stand(WAIT + 1, target=0.8)
  outs = run(r, frames)
  s = 5 + WAIT + 1 + 20 + 3
  assert outs[s:s + WAIT] == [(0.8, True)] * WAIT and outs[s + WAIT] != (0.8, True)


def scenario(make, level, seed=1208, frames=3000):
  """test_19: seeded frames over every input of constrain (standing, rolling, allowed, the stop, the target, leads, the candidates
  apart, turns); per frame (target, stop, phase, kovaLeadGo). `make(level)` gives the profile."""
  rng = random.Random(seed + int(level))
  profile, prev, rows, v, track = make(level), 0.0, [], 0.0, 3
  for i in range(frames):
    if rng.random() < 0.05:
      v = rng.choice((0.0, 0.0, 0.0, 0.05, 0.2, 0.35, 1.0, 5.0, 9.0, 12.0))
    if rng.random() < 0.02:
      track += 1
    lead = None if rng.random() < 0.2 else LeadObservation(track, rng.uniform(3.0, 25.0), rng.uniform(0.0, 3.0), T0 + i * DT_NS)
    go = None if rng.random() < 0.3 else LeadGoInputs(rng.uniform(-0.5, 1.5), rng.random() < 0.6, rng.uniform(-1.0, 2.0),
                                                       rng.random() < 0.2, rng.choice((float("nan"), 3.0, 6.2, 8.0)))
    lat, curvature = (0.0, 0.0) if rng.random() < 0.8 else (rng.uniform(-2.5, 2.5), rng.uniform(-0.05, 0.05))
    out, stop = profile.constrain(lead, allowed=rng.random() > 0.03, standing=v == 0.0 and rng.random() < 0.97, v_ego=v,
                                  should_stop=rng.random() < 0.3, target_accel=rng.uniform(-2.0, 2.5), previous_accel=prev,
                                  now_ns=T0 + i * DT_NS, dt=DT_MDL, lat_accel=lat, curvature=curvature, lead_go=go)
    rows.append((out, stop, int(profile.phase), int(profile.lead_go_state)))
    prev = out
  return rows


# sha256 of repr(scenario(...)) with launch_profile.py of 459b44901 (the reactions of LAUNCH_PROFILE without the two fields), made by
# kova_standrelease2_1208 r2/scripts/base459_sr.py 12/08 (the module of that commit loaded apart, the same scenario)
BASE_459B44901 = {
  P.aggressive: "d5dbaf980bbeddfcd7ae4e5b7effad195b571e7de555fa3b0da210286afe1085",
  P.standard: "59547cbbbe7c591c0964bc7a62fcbf05f3bb2069e03e0a3826531410fe821d0b",
  P.relaxed: "467ac665930a023cd195d038f048cd362841872182d79a3e9534d8e74e1b8ab7",
  P.moreRelaxed: "34bcada2a0a9fc8ae504b1b9d6b4523ba410561a77b46582faa8792ab9f02005",
}


@pytest.mark.parametrize("level", LEVELS)
def test_19_both_fields_off_is_459b44901_byte_for_byte(level):
  rows = scenario(lambda lv: LaunchProfile(zeroed(lv)), level)
  assert hashlib.sha256(repr(rows).encode()).hexdigest() == BASE_459B44901[level]
  assert scenario(lambda lv: LaunchProfile(LAUNCH_PROFILE[lv]), level) != rows  # the table as it is waits (and level 1 catches up)
