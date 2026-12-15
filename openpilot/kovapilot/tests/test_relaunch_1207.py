"""kova_relaunch_1207 (janpoo 2026-12-07 10:51:51 '앞차량 감지에 따른 재출발이 제대로 안되는 경우도 있었어 ... 재출발 간격은 차량간격에 상관없이
감지 후 바로 출발하고, 대신 차량감지에 따른 가속만 차이', 11:16:10 '1. A 같이 출발해 2. A'): every level departs without waiting — no start
hold, no hold on a stopped lead's departure (it never ended when the radar lost or replaced the leaving lead: logs 000007e6 /
000007e9 of 2026-12-07, only the driver's accelerator started), no creep cap (the planner's own 0.1 m/s^2 stop line on every level);
the levels differ only in the acceleration rise and cap, which stay as they were (kova_launchaccel_1205).
KOVA: 1~4칸 모두 기다림 없이 바로 출발(대기·앞차 떠남 기다림·굴러가기 전 문턱 없음), 칸별 차이는 오름·상한만(그대로)."""
import pytest

from openpilot.common.realtime import DT_MDL
from openpilot.kovapilot.config.personality_weights import LAUNCH_PROFILE, TURN_PROFILE
from openpilot.kovapilot.longitudinal.launch_profile import LaunchPhase, LaunchProfile, TurnReaction
from openpilot.kovapilot.tests.test_launch_profile import DT_NS, LEVELS, P, lead_at, planner_drive, step

# kova_launchaccel_1205 rises; caps since kova_accelup_1207 (janpoo 2026-12-07 11:58:11, 1. A; before 2.0 / 1.8 / 1.4 / 1.1)
RISE_AND_CAP = {P.aggressive: (None, 2.0), P.standard: (2.0, 2.0), P.relaxed: (1.3, 1.6), P.moreRelaxed: (0.8, 1.3)}
TURN = {P.aggressive: TurnReaction(None, 2.0), P.standard: TurnReaction(1.6, 1.6), P.relaxed: TurnReaction(1.0, 1.2),
        P.moreRelaxed: TurnReaction(0.6, 0.9)}


def rise_frames(level):
  """Frames of the rise under the planner's 0.1 m/s^2 stop line before the stop request ends (0 without a jerk limit)."""
  jerk = LAUNCH_PROFILE[level].jerk
  if jerk is None:
    return 0
  k = 1
  while jerk * DT_MDL * k < 0.1 - 1e-12:
    k += 1
  return k - 1


@pytest.mark.parametrize("level", LEVELS)
def test_no_level_waits(level):
  r = LAUNCH_PROFILE[level]
  assert (r.start_hold_ns, r.lead_hold_ns, r.creep_accel) == (0, None, None)


def test_rise_and_cap_by_level_stay():
  assert {p: (LAUNCH_PROFILE[p].jerk, LAUNCH_PROFILE[p].accel_cap) for p in LEVELS} == RISE_AND_CAP
  assert {p: LAUNCH_PROFILE[p].turn for p in LEVELS} == TURN == dict(TURN_PROFILE)


@pytest.mark.parametrize("level", LEVELS)
def test_planner_wants_to_move_the_launch_rises_in_that_frame(level):
  # standing behind a stopped lead (the planner stops), then the planner wants to move: the launch rises in that very frame;
  # its stop request is the planner's own 0.1 m/s^2 line only (no hold), so it ends after rise_frames(level) frames
  r = LAUNCH_PROFILE[level]
  profile = LaunchProfile(r)
  for i in range(30):
    assert step(profile, i, target=-0.2, should_stop=True, lead=lead_at(i * DT_MDL, 6.0, 0.0)) == (-0.2, True)
  prev, outs = 0.0, []
  # kova_standrelease_1208 (janpoo 2026-12-08 12:43:25 '1. A'): standing, the 0.5 s confirm first (the target as it comes in, the stop
  # request), then the launch rises as before
  wait = r.stand_release_confirm_ns // DT_NS
  for k in range(wait + 10):
    i = 30 + k
    prev, stop = step(profile, i, target=0.8, prev=prev, lead=lead_at(i * DT_MDL, 6.0 + 0.2 * k, 2.0))
    outs.append((prev, stop))
  assert all(o == (0.8, True) for o in outs[:wait])
  outs = outs[wait:]
  assert outs[0][0] > 0.0
  assert all(stop == (a < 0.1) for a, stop in outs)
  assert next(k for k, (_, stop) in enumerate(outs) if not stop) == rise_frames(level)
  assert profile.phase == LaunchPhase.ramp


@pytest.mark.parametrize("level", LEVELS)
@pytest.mark.parametrize("lost", ("gone", "replaced"))
def test_a_lost_or_replaced_leaving_lead_does_not_hold(level, lost):
  # the 12/07 logs: the lead stood, then drove off more than 1 m to the side (lost) or got a new radar track (replaced);
  # the launch used to wait for its departure forever on levels 3 and 4. Now it rises as soon as the planner wants to move.
  profile = LaunchProfile(LAUNCH_PROFILE[level])
  for i in range(12):
    step(profile, i, target=-0.2, should_stop=True, lead=lead_at(i * DT_MDL, 6.0, 0.0))
  # kova_standrelease_1208 (janpoo 2026-12-08 12:43:25 '1. A'): standing, the 0.5 s confirm first, so 0.5 s more of it
  n = 20 + LAUNCH_PROFILE[level].stand_release_confirm_ns // DT_NS
  leads = [None] * n if lost == "gone" else [lead_at((12 + k) * DT_MDL, 9.0 + k * 0.1, 2.0, track=4) for k in range(n)]
  prev = 0.0
  for k, lead in enumerate(leads):
    prev, stop = step(profile, 12 + k, target=0.8, prev=prev, lead=lead)
    assert prev > 0.0
  assert not stop and prev == pytest.approx(0.8)


@pytest.mark.parametrize("level", LEVELS)
def test_planner_stop_request_ends_with_the_planner_behind_a_leaving_lead(level):
  # closed loop (test_launch_profile.planner_drive): the lead stands 6 m ahead, then drives off at 1.5 m/s^2 from 2 s. The stop
  # request ends at most rise_frames(level) frames after the planner without the launch state, never later (no hold)
  lead = lambda t: (6.0 + max(0.0, t - 2.0) ** 2 * 0.75, max(0.0, t - 2.0) * 1.5)  # noqa: E731
  new, base = planner_drive(level, lead=lead), planner_drive(level, launch=False, lead=lead)
  off_new = next(t for t, v, a, stop, d in new if t >= 2.0 and not stop)
  off_base = next(t for t, v, a, stop, d in base if t >= 2.0 and not stop)
  # kova_standrelease_1208 (janpoo 2026-12-08 12:43:25 '1. A'): standing, the 0.5 s confirm first
  wait = LAUNCH_PROFILE[level].stand_release_confirm_ns / 1e9
  assert off_base + wait - 1e-9 <= off_new <= off_base + wait + rise_frames(level) * DT_MDL + 1e-9
  # and the car never gets closer to the lead than without the launch state
  assert min(d for *_, d in new) >= min(d for *_, d in base) - 1e-6
