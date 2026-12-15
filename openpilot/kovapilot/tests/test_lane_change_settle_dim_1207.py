"""kova_lc2lanefix_1207 (janpoo 2026-12-07 07:17:15 A, 14:18:10): the new-lane settle (kova_lcsettle_1204) on dim lines.
A lane change whose new lane was seen as it crossed (both lines of the followed pair at SETTLE_LINE_PROB 0.5 or more in a frame
within SETTLE_PATH_WAIT_S of the crossing) may start the settle with both lines at SETTLE_DIM_LINE_PROB (0.3) or more after
that; one whose new lane was dim at the crossing (drive 000007d1 19:56:42) needs 0.5 as before; before it starts, the car within
SETTLE_FAR_LINE_MARGIN (0.3 m) of the far line ends the watch. Drive 000007e6 segment 17 (2026-12-07 06:18:22, kova_lc2lane_1207):
the lines were 0.54-0.87 for 17 frames after the first crossing, the model path 4 s ahead went past the far line at 06:18:24.91
with the lines at 0.36, they stayed at 0.01-0.22 until the second crossing (06:18:28.22), where the settle started 0.00 m from the
far line. The world is the stand-in for the driving model of test_lane_change_settle_1204 (an assumption, not the real model).
Tests marked 'as before' pass on the code before kova_lc2lanefix_1207 as well.
"""
import numpy as np
import pytest

from openpilot.cereal import log
from openpilot.common.realtime import DT_MDL
from openpilot.kovapilot.lateral import auto_lane_change as alc_mod
from openpilot.kovapilot.tests.test_lane_change_settle_1204 import FAR, SETTLE, W, World, begin, settle_rows

LCS = log.LaneChangeState
LCD = log.LaneChangeDirection
AS = alc_mod.AutoState
S_PATH = (AS.settlePath, AS.settlePathUrgent)
S_PAST = (AS.settlePast, AS.settlePastUrgent)
HAS_DIM = hasattr(alc_mod, "SETTLE_DIM_LINE_PROB")  # False on the code before kova_lc2lanefix_1207


def dim_lane_change(line_prob, path_after=FAR - 0.6, path_until=0.95, seconds=8.0, p0=0.0, back_at=None, drop=False):
  """A left lane change (begin(), closed loop): the new lane's lines (laneLineProbs 1-2) at line_prob(n) in the frame n after
  the crossing (n = 0 at the crossing; line_prob(-1) before it), the model path at the new lane centre until path_until s after
  the crossing, then to path_after (back to the new lane centre at back_at s); the model lane change probability stays 0.9
  (drive 000007e6: 0.75-0.94) unless drop (to 0 once the car is within 0.3 m of the new lane centre with the path there)."""
  w = begin(p0=p0, target=-W)
  w.probs = [0.9, line_prob(-1), line_prob(-1), 0.9]
  crossed = None
  clear = [False] * len(w.rows)  # settle_clear after each frame, by row (the code before has none)
  for _ in range(int(round(seconds / DT_MDL))):
    w.step()
    clear.append(bool(getattr(w.alc, "settle_clear", False)))
    if crossed is None and w.rows[-1].crossed:
      crossed = len(w.rows) - 1
    n = None if crossed is None else len(w.rows) - 1 - crossed
    p = line_prob(-1 if n is None else n + 1)  # for the next frame
    w.probs = [0.9, p, p, 0.9]
    if n is not None and (n + 1) * DT_MDL >= path_until:
      w.target = path_after
    if n is not None and back_at is not None and (n + 1) * DT_MDL >= back_at:
      w.target = -W
    if drop and w.prob and abs(w.p + W) < 0.3 and abs(w.target + W) < 0.01:
      w.prob = 0.0
  assert crossed is not None
  w.crossed_at, w.clear = crossed, clear
  return w


def lines(at_cross, after, keep=17):
  """at_cross before the crossing and for `keep` frames from it (000007e6: 17 frames at 0.54-0.87), after from then on."""
  return lambda n: at_cross if n < keep else after


def first_settle(w):
  return next((i for i, r in enumerate(w.rows) if r.settling), None)


def record_ends(w):
  ends = []
  end = w.alc.end_settle

  def wrapped(why=""):
    ends.append(why)
    return end(why)
  w.alc.end_settle = wrapped
  return ends


@pytest.mark.parametrize("after", [0.36, 0.30])
def test_a_seen_at_the_crossing_settles_on_dim_lines(after):
  # 000007e6 06:18:24.91 kind: seen at the crossing, then the path 4 s ahead past the far line with the lines at 0.36 (0.30: the
  # threshold); before kova_lc2lanefix_1207 nothing started until the lines were seen again
  w = dim_lane_change(lines(0.9, after), seconds=10.0)
  i = first_settle(w)
  assert i is not None and w.rows[i].state in S_PATH
  assert i - w.crossed_at >= round(0.95 / DT_MDL)  # when the path went past the far line, not before
  assert any(w.clear[w.crossed_at:w.crossed_at + alc_mod.SETTLE_PATH_WAIT_FRAMES])  # marked at the crossing
  assert min(r.p for r in w.rows) > FAR + 1.0  # the car stays in the first new lane (the far line 1.8 m from its centre)


@pytest.mark.parametrize("at_cross,after", [(0.05, 0.36), (0.05, 0.45), (0.45, 0.45)])
def test_b_dim_at_the_crossing_as_before(at_cross, after):
  # as before: drive 000007d1 19:56:42 kind (lines 0.01-0.05 at the crossing, not a crossing): no start below 0.5 after it
  w = dim_lane_change(lines(at_cross, after))
  assert not settle_rows(w) and all(r.state not in SETTLE for r in w.rows)
  assert not any(w.clear)


def test_b_seen_only_after_the_window_as_before():
  # as before: the lines seen only 0.6 s after the crossing (outside SETTLE_PATH_WAIT_S, no reason then) do not mark it
  w = dim_lane_change(lambda n: 0.9 if n == 12 else 0.36, path_until=0.8)
  assert not settle_rows(w)
  assert not any(w.clear)


def test_c_marked_but_below_the_dim_threshold_as_before():
  # as before: seen at the crossing, then 0.29 (under SETTLE_DIM_LINE_PROB): no start
  w = dim_lane_change(lines(0.9, 0.29))
  assert not settle_rows(w) and all(r.state not in SETTLE for r in w.rows)


def scripted_to_far(gap, heading=-0.02):
  """A left lane change moved by hand (open loop, test_lane_change_settle_1204 scripted_crossing kind) with the new lane's
  lines dim (0.05) until the car is `gap` m inside the far line of the new lane (negative: past it), then seen (0.9) for 1 s
  (000007e6 06:18:28.22: the lines seen again in the frame of the second crossing, the car 0.00 m from the far line)."""
  w = World(p=0.2)
  w.seconds(2.0, move=False)
  w.on_start = lambda w_: setattr(w_, "prob", 0.9)
  w.blinker("left")
  w.target = -W
  while w.started_at is None:
    w.step(move=False)
  w.probs = [0.9, 0.05, 0.05, 0.9]
  ends = record_ends(w)
  end = FAR + gap
  for p in list(np.arange(0.2, end, -0.08)) + [end]:
    w.p = p
    w.heading = heading if p <= -W else -0.03
    w.step(move=False)
  assert any(r.crossed for r in w.rows) and not settle_rows(w)
  w.probs = [0.9] * 4
  w.step(20, move=False)
  return w, ends


@pytest.mark.parametrize("gap", [0.25, 0.004])
def test_d_within_the_margin_of_the_far_line_ends_the_watch(gap):
  # 000007e6 06:18:28.22 kind (0.00 m): the lines seen again with the car within SETTLE_FAR_LINE_MARGIN of the far line, before
  # the settle started: no settle, the watch ends (before kova_lc2lanefix_1207 it started and pulled the car back)
  w, ends = scripted_to_far(gap)
  assert not settle_rows(w)
  assert "past_far_line" in ends and w.alc.settle_dir == LCD.none


def test_d_past_the_far_line_as_before():
  # as before: past the far line (the driver took it on): no settle, the watch ends
  w, ends = scripted_to_far(-0.1)
  assert not settle_rows(w)
  assert "past_far_line" in ends and w.alc.settle_dir == LCD.none


def test_d_outside_the_margin_settles_as_before():
  # as before: 0.35 m inside the far line, past the centre and moving on: (b) starts it
  w, ends = scripted_to_far(0.35)
  rows = settle_rows(w)
  assert rows and rows[0].state in S_PAST
  assert "past_far_line" not in ends


@pytest.mark.parametrize("p0", [-0.8, -0.3, 0.2])  # 1.0, 1.5 and 2.0 m from the line
@pytest.mark.parametrize("pattern", ["seen_then_dim", "dim", "seen"])
def test_e_normal_lane_change_never_settles_as_before(p0, pattern):
  # as before: the model settles at the new lane centre ((a) (b) (c) never hold): no settle state or curvature in any frame,
  # whatever the lines do after the crossing
  prob = {"seen_then_dim": lines(0.9, 0.36), "dim": lines(0.36, 0.36), "seen": lines(0.9, 0.9)}[pattern]
  w = dim_lane_change(prob, path_after=-W, p0=p0, seconds=16.0, drop=True)
  assert all(not r.settling and not r.b and r.state not in SETTLE for r in w.rows)
  assert w.dh.lane_change_state == LCS.off  # the lane change ended


def dim_settling(after=0.36, **kw):
  w = dim_lane_change(lines(0.9, after), seconds=kw.pop("seconds", 8.0), **kw)
  assert w.alc.settling
  return w


def test_f_dim_start_driver_toward_the_next_lane_ends_it_at_once():
  w = dim_settling()
  w.cs.steeringTorque = 150.0  # left: toward the next lane, below steeringPressed
  w.step(alc_mod.SETTLE_HAND_FRAMES)
  assert w.alc.settling  # 0.3 s: not yet
  w.step()
  assert not w.alc.settling and w.alc.settle_end == "driver"
  w.step(20)
  assert all(not r.settling for r in w.rows[-20:])  # once per lane change


def test_f_dim_start_hands_back_after_ten_seconds_at_most():
  # the model keeps pointing past the far line with the lines dim: held at most RETURN_TIME_MAX, in the new lane
  w = dim_lane_change(lines(0.9, 0.36), path_after=FAR - 0.9, seconds=18.0)
  on = [i for i, r in enumerate(w.rows) if r.settling]
  assert on and w.alc.settle_end in ("time", "stopped")
  assert len(on) * DT_MDL <= alc_mod.RETURN_TIME_MAX + DT_MDL
  assert all(FAR < w.rows[i].p < -0.5 * W for i in on[20:])


def test_f_dim_start_new_lane_lost_ends_it():
  # the new lane matched to no model lane for more than SETTLE_LOST_S (its lines dim: no re-attach at 0.5): ends as before
  w = dim_settling()
  w.line_offset, w.probs = 1.2, [0.9, 0.36, 0.36, 0.9]
  w.step(alc_mod.SETTLE_LOST_FRAMES)
  assert w.alc.settling
  w.step(2)
  assert not w.alc.settling and w.alc.settle_end == "lost"


def test_f_dim_start_hands_back_when_centred():
  w = dim_lane_change(lines(0.9, 0.36), back_at=3.5, seconds=16.0, drop=True)
  on = [i for i, r in enumerate(w.rows) if r.settling]
  assert on and w.alc.settle_end == "centred" and not w.alc.settling
  assert abs(w.rows[on[-1] + 1].p + W) < alc_mod.RETURN_DONE_OFFSET


def test_f_lines_going_dim_after_the_start_change_nothing_as_before():
  # as before: once started (lines seen), the lines going dim (0.1) change no frame of the settle
  def run(dim):
    w = begin(target=-W)
    crossed, started = None, None
    for _ in range(int(round(9.0 / DT_MDL))):
      w.step()
      if crossed is None and w.rows[-1].crossed:
        crossed = len(w.rows) - 1
      if crossed is not None and (len(w.rows) - crossed) * DT_MDL >= 0.95:
        w.target = FAR - 0.6
      if started is None and w.rows[-1].settling:
        started = len(w.rows) - 1
      if dim and started is not None:
        w.probs = [0.9, 0.1, 0.1, 0.9]
    return w, started
  bright, s0 = run(False)
  dim, s1 = run(True)
  assert s0 is not None and s0 == s1
  assert [(r.settling, r.sent, r.state) for r in bright.rows] == [(r.settling, r.sent, r.state) for r in dim.rows]
  assert bright.alc.settle_end == dim.alc.settle_end


def test_g_the_mark_is_per_lane_change():
  # the first lane change seen at its crossing (marked, settles normally: no settle), the next one from the new lane dim at
  # its crossing (0.05) then 0.36 with the path past its far line: no settle (the mark of the first does not carry over)
  w = begin(target=-W)
  first_marked, second_marked = False, False
  phase, crossed2, t_off, t_on = 1, None, None, None
  for _ in range(int(round(26.0 / DT_MDL))):
    w.step()
    clear = bool(getattr(w.alc, "settle_clear", False))
    if phase == 1:
      first_marked = first_marked or clear
      if w.prob and abs(w.p + W) < 0.3 and w.rows[-1].crossed:
        w.prob = 0.0
      if any(r.crossed for r in w.rows) and w.dh.lane_change_state == LCS.off:
        phase, t_off = 2, len(w.rows)
        w.blinker(None)
    elif phase == 2 and len(w.rows) - t_off >= 10:
      phase, t_on = 3, len(w.rows)
      w.probs = [0.9, 0.05, 0.05, 0.9]
      w.on_start = lambda w_: (setattr(w_, "target", -2.5 * W - 0.6), setattr(w_, "prob", 0.9))
      w.blinker("left")
    elif phase == 3:
      if crossed2 is None and w.started_at is not None and w.started_at >= t_on and w.rows[-1].crossed:
        crossed2 = len(w.rows) - 1
      if crossed2 is not None:
        second_marked = second_marked or clear
        if len(w.rows) - 1 - crossed2 >= 3:
          w.probs = [0.9, 0.36, 0.36, 0.9]
  assert first_marked == HAS_DIM  # the first lane change was marked (the code before has no mark)
  assert crossed2 is not None and not second_marked
  assert not any(r.settling for r in w.rows)
