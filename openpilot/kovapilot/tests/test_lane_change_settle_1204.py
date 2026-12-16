"""kova_lcsettle_1204 (janpoo 2026-12-04 10:15 B, plan 11:07 / 11:08): after a lane change has crossed into the new lane,
the car is steered to the centre of that new lane when (a) the model path 4 s ahead is past the far line of the new lane,
(b) the car is more than 0.5 m past the new lane centre and still moving toward the next lane, or (c) the lane change
started within 0.4 m of the line (from the crossing, urgent). Drives 000007d1 20:02:12 and 000007cf 07:35:59
(kova_mergelc2_1204). The world here is a stand-in for the driving model (an assumption, not the real model): a straight
road, lanes W wide, the model path going to `target` over 4 s and the model curvature pursuing that path.
"""
from types import SimpleNamespace

import numpy as np
import pytest

from openpilot.cereal import custom  # KOVA kova_up10_1215 3부: our capnp types are in custom.capnp
from openpilot.cereal import log
from openpilot.common.realtime import DT_MDL
from openpilot.kovapilot.lateral import auto_lane_change as alc_mod
from openpilot.kovapilot.lateral.auto_lane_change import MODE_AUTO, MODE_NUDGE, RETURN_PROFILES, AutoLaneChange, AutoState, curvature_per_degree
from openpilot.kovapilot.lateral.lane_centering import LaneCentering
from openpilot.kovapilot.tests.test_auto_lane_change import car_params, no_tracks
from openpilot.selfdrive.controls.lib.desire_helper import DesireHelper

LCS = log.LaneChangeState
LCD = log.LaneChangeDirection
DM = log.DriverMonitoringState
KDM = custom.KovaDriverMonitoring  # kova_up10_1215 5부 B: the off reason is in kovaDriverMonitoring
W = 3.6
X = np.linspace(0.0, 100.0, 33)
T_IDXS = np.array([10.0 * (i / 32) ** 2 for i in range(33)])
# the settle states (getattr: the same file also runs on the code before kova_lcsettle_1204, where they do not exist, to count
# which tests fail there)
S_PATH, S_PATH_U, S_PAST, S_PAST_U, S_LATE = (getattr(AutoState, n, None) for n in ("settlePath", "settlePathUrgent", "settlePast",
                                                                                   "settlePastUrgent", "settleLate"))
SETTLE = tuple(s for s in (S_PATH, S_PATH_U, S_PAST, S_PAST_U, S_LATE) if s is not None)
FAR = -1.5 * W  # the far line of the new lane (left lane change)


def smooth(s):
  s = np.clip(s, 0.0, 1.0)
  return s ** 3 * (10 - 15 * s + 6 * s ** 2)


class World:
  """The car at p (m, right positive, the original lane centred at 0) heading `heading` rad right of the road. The model
  sees the lane it is in as its current lane (laneLines 1-2) and plans its path from the car to `target` over 4 s."""

  def __init__(self, v=15.0, mode=MODE_AUTO, p=0.0):
    self.v, self.p, self.heading = v, p, 0.0
    self.target = p
    self.alc = AutoLaneChange(car_params(True, radar=True), mode=mode)
    self.dh = DesireHelper()
    self.cs = SimpleNamespace(vEgo=v, leftBlinker=False, rightBlinker=False, steeringPressed=False, steeringTorque=0.0,
                              leftBlindspot=False, rightBlindspot=False, blindspotFresh=True, brakePressed=False,
                              cruiseState=SimpleNamespace(available=True))
    self.cc = SimpleNamespace(enabled=True, latActive=True)
    self.dm = SimpleNamespace(disableReason=KDM.DisableReason.none, alertLevel=DM.AlertLevel.none)
    self.prob = 0.0
    self.last = None
    self.car_k = 0.0
    self.rows = []
    self.on_start = None  # called once when the lane change starts
    self.started_at = None
    self.shift = 0.0  # the model calls the next lane its current lane this far (m, right positive) before the car centre gets there
    self.probs = [0.9] * 4  # laneLineProbs
    self.line_offset = 0.0  # m added to every lane line (a model that misreads the lines)

  def model(self):
    c = round((self.p + self.shift) / W)
    lines = [SimpleNamespace(x=X, y=(Y - self.p) - self.heading * X + self.line_offset) for Y in (c * W + k * W for k in (-1.5, -0.5, 0.5, 1.5))]
    x = self.v * T_IDXS
    y = (self.target - self.p) * smooth(T_IDXS / 4.0) - self.heading * x
    look = max(self.v * 1.5, 10.0)
    k = 2.0 * float(np.interp(look, x, y)) / look ** 2
    return SimpleNamespace(laneLines=lines, laneLineProbs=list(self.probs), roadEdges=[lines[0], lines[3]],
                           position=SimpleNamespace(t=T_IDXS, x=x, y=y), action=SimpleNamespace(desiredCurvature=k))

  def step(self, n=1, move=True):
    for _ in range(n):
      m = self.model()
      sm = {"carState": self.cs, "carControl": self.cc, "driverMonitoringState": self.dm, "kovaDriverMonitoring": self.dm, "radarTracks": no_tracks(),
            "controlsState": SimpleNamespace(curvature=self.car_k)}
      self.alc.update(sm, m, self.dh.lane_change_state, self.prob)
      before = self.dh.lane_change_state
      self.dh.update(self.cs, self.cc.latActive, self.prob, self.alc)
      if before != LCS.laneChangeStarting and self.dh.lane_change_state == LCS.laneChangeStarting:
        self.started_at = len(self.rows)
        if self.on_start is not None:
          self.on_start(self)
      state = self.alc.publish_state(self.dh.lane_change_state)
      model_k = float(m.action.desiredCurvature)
      out = self.alc.return_curvature(m, self.v, self.last)
      settle = getattr(self.alc, "settle_curvature", None)
      if out is None and settle is not None:
        out = settle(m, self.v, self.last)
      sent = model_k if out is None else out
      self.rows.append(SimpleNamespace(p=self.p, heading=self.heading, state=state, lcs=self.dh.lane_change_state,
                                       settling=bool(getattr(self.alc, "settling", False)), sent=sent, model=model_k,
                                       b=out is not None and not self.alc.returning, ret=self.alc.returning, crossed=self.alc.crossed))
      self.last = sent
      if move:
        for _ in range(5):  # 100 Hz inside a model frame
          self.heading += sent * self.v * DT_MDL / 5
          self.p += self.v * np.sin(self.heading) * DT_MDL / 5
        self.car_k = sent
    return self.rows[-1]

  def seconds(self, t, move=True):
    return self.step(int(round(t / DT_MDL)), move)

  def blinker(self, side):
    self.cs.leftBlinker, self.cs.rightBlinker = side == "left", side == "right"


def begin(p0=0.0, target=-W, v=15.0, nudge=False, mode=MODE_AUTO, b=True):
  """A left lane change from p0 (m from the original lane centre, right positive): blinker on (and the nudge held until
  the start); at the start the model path goes to `target` with the lane change probability 0.9. b False: no settle
  (as before kova_lcsettle_1204)."""
  w = World(v=v, mode=mode, p=p0)
  if not b:
    w.alc.settle_reason_now = lambda model: ""
  w.seconds(2.0)  # the blind spot and the side lane clear for a while first

  def start(w_):
    w_.target, w_.prob = target, 0.9
    w_.cs.steeringPressed, w_.cs.steeringTorque = False, 0.0
  w.on_start = start
  w.blinker("left")
  if nudge:
    w.cs.steeringPressed, w.cs.steeringTorque = True, 300.0
  return w


def lane_change(p0=0.0, target=-W, v=15.0, nudge=False, mode=MODE_AUTO, seconds=14.0, beyond_until=None, prob_until=None, b=True):
  """begin(), then the model path goes to the new lane centre beyond_until s after the start (None: stays at target); the
  probability drops to 0 once the car is within 0.3 m of the new lane centre with the path there (or at prob_until s)."""
  w = begin(p0, target, v, nudge, mode, b)
  for _ in range(int(round(seconds / DT_MDL))):
    w.step()
    if w.started_at is None:
      continue
    t = (len(w.rows) - 1 - w.started_at) * DT_MDL
    if beyond_until is not None and t >= beyond_until:
      w.target = -W
    if w.prob and ((abs(w.p + W) < 0.3 and abs(w.target + W) < 0.01 and prob_until is None) or
                   (prob_until is not None and t >= prob_until)):
      w.prob = 0.0
  return w


def settle_rows(w):
  return [r for r in w.rows if r.settling]


def test_a_model_path_past_the_far_line_settles_to_the_new_lane():
  # (a): after crossing the model goes on to 0.6 m past the far line of the new lane (drive 000007d1 20:02:12 kind)
  w = lane_change(target=FAR - 0.6, seconds=8.0, prob_until=99.0)
  before = lane_change(target=FAR - 0.6, seconds=8.0, prob_until=99.0, b=False)
  rows = settle_rows(w)
  assert rows and rows[0].state in (S_PATH, S_PATH_U) and rows[0].state is not None
  first = next(i for i, r in enumerate(w.rows) if r.settling)
  assert first >= next(i for i, r in enumerate(w.rows) if r.crossed)  # only after the crossing
  assert not settle_rows(before)
  assert min(r.p for r in before.rows) < -W - 0.6  # before: on past the new lane centre toward the next lane
  # now: in the new lane, less than 0.3 m past its centre, still holding while the model points past the far line
  assert min(r.p for r in w.rows) > -W - 0.3 and w.alc.settling


def test_a_needs_the_path_past_the_far_line():
  # the same lane change with the model path at the new lane centre: no settle
  w = lane_change(target=-W, seconds=9.0)
  assert any(r.crossed for r in w.rows)
  assert not settle_rows(w) and all(r.state not in SETTLE for r in w.rows)


def scripted_crossing(after, heading, target=-W):
  """A left lane change moved by hand (open loop): from 2.0 m from the line across it to `after` m past the new lane
  centre, held there at `heading` (rad, right positive); the model path to `target`."""
  w = World(p=0.2)
  w.seconds(2.0, move=False)
  w.on_start = lambda w_: setattr(w_, "prob", 0.9)
  w.blinker("left")
  w.target = target
  while w.started_at is None:
    w.step(move=False)
  for p in list(np.arange(0.2, -W - after, -0.08)) + [-W - after] * 10:
    w.p = p
    w.heading = heading if p <= -W else -0.03
    w.step(move=False)
  return w


@pytest.mark.parametrize("after,heading,on", [(0.6, -0.02, True), (0.4, -0.02, False), (0.6, 0.02, False)])
def test_b_past_the_centre_moving_on(after, heading, on):
  # (b): more than 0.5 m past the new lane centre and still moving toward the next lane (heading left)
  w = scripted_crossing(after, heading)
  states = {r.state for r in w.rows if r.settling}
  if on:
    assert states and states <= {S_PAST, S_PAST_U}
  else:
    assert not states


@pytest.mark.parametrize("line,late", [(0.15, True), (0.2, True), (1.0, False)])
def test_c_late_start_settles_from_the_crossing_urgent(line, late):
  # (c): the lane change started with the car centre `line` m from the line (drive 000007d1 0.15 m, 000007cf 0.2 m)
  w = lane_change(p0=-W / 2 + line, target=-W, seconds=6.0)
  crossed = next(i for i, r in enumerate(w.rows) if r.crossed)
  if late:
    assert w.rows[crossed].settling and w.rows[crossed].state == S_LATE
    per = curvature_per_degree(w.alc.vm, w.v)
    steps = [abs(b.sent - a.sent) for a, b in zip(w.rows[crossed:], w.rows[crossed + 1:], strict=False) if b.settling]
    assert max(steps) <= RETURN_PROFILES["urgent"].rate_deg_s * DT_MDL * per + 1e-9
    assert min(r.p for r in w.rows) > -W - 0.3  # never more than 0.3 m past the new lane centre
  else:
    assert not any(r.state == S_LATE for r in w.rows if S_LATE is not None)


@pytest.mark.parametrize("far_past,on", [(0.6, True), (None, False)])
def test_right_lane_change_relabelled_before_the_centre_crosses(far_past, on):
  # 2026-12-03 07:47 / 08:35 kind: the model relabels the lines while the car centre is still 0.3 m short of the line; the
  # new lane is the model's current lane then (not the lane the car centre is in), so the settle never steers back
  w = World(p=0.0)
  w.shift = 0.3
  w.seconds(2.0)
  target = 1.5 * W + far_past if far_past is not None else W
  w.on_start = lambda w_: (setattr(w_, "target", target), setattr(w_, "prob", 0.9))
  w.blinker("right")
  for _ in range(int(8.0 / DT_MDL)):
    w.step()
  crossed = next(i for i, r in enumerate(w.rows) if r.crossed)
  assert w.rows[crossed].p < W / 2  # relabelled before the car centre was over the line
  assert any(r.settling for r in w.rows) == on
  assert min(r.p for r in w.rows[crossed:]) > W / 2 - 0.35  # never back toward the original lane
  if on:
    assert max(r.p for r in w.rows[crossed:]) < W + 0.3  # less than 0.3 m past the new lane centre toward the next lane


def test_hands_back_when_centred_and_the_curvature_joins():
  # the model goes past the far line for 3.5 s after the start, then settles at the new lane centre
  w = lane_change(target=FAR - 0.6, beyond_until=3.5, seconds=12.0)
  on = [i for i, r in enumerate(w.rows) if r.settling]
  assert on and w.alc.settle_end == "centred" and not w.alc.settling
  end = on[-1] + 1
  per = curvature_per_degree(w.alc.vm, w.v)
  step = RETURN_PROFILES["normal"].rate_deg_s * DT_MDL * per
  # the hand-back: the sent curvature goes over to the model's at most one normal angle rate step a frame, then is the model's
  joined = next(i for i in range(end, len(w.rows)) if not w.rows[i].b)
  assert joined - end <= alc_mod.SETTLE_JOIN_FRAMES
  assert all(abs(w.rows[i].sent - w.rows[i - 1].sent) <= step + 1e-9 for i in range(end, joined + 1))
  assert all(r.sent == r.model for r in w.rows[joined:])
  assert abs(w.rows[end].p + W) < alc_mod.RETURN_DONE_OFFSET
  assert all(abs(r.p + W) < 0.35 for r in w.rows[end - round(alc_mod.RETURN_DONE_TIME / DT_MDL):end])


def test_hands_back_after_ten_seconds_at_most():
  # drive 000007cf 07:35:59 kind: the model keeps pointing past the far line and the probability stays up
  w = lane_change(target=FAR - 0.9, seconds=16.0, prob_until=99.0)
  on = [i for i, r in enumerate(w.rows) if r.settling]
  assert on and w.alc.settle_end in ("time", "stopped")
  assert len(on) * DT_MDL <= alc_mod.RETURN_TIME_MAX + DT_MDL
  assert all(FAR < w.rows[i].p < -0.5 * W for i in on[20:])  # while it holds, the car stays in the new lane


def settling_world(target=FAR - 0.6):
  w = begin(target=target)
  for _ in range(int(6.0 / DT_MDL)):
    w.step()
    if len(settle_rows(w)) > 10:
      break
  assert w.alc.settling
  return w


def test_driver_toward_the_next_lane_ends_it_at_once():
  w = settling_world()
  w.cs.steeringTorque = 150.0  # left: toward the next lane, below steeringPressed (CAN-FD 250)
  w.step(alc_mod.SETTLE_HAND_FRAMES)
  assert w.alc.settling  # 0.3 s: not yet
  w.step()
  assert not w.alc.settling and w.alc.settle_end == "driver"
  w.step(20)
  assert all(not r.settling for r in w.rows[-20:])  # once per lane change


def test_driver_toward_the_centre_keeps_it_following_the_car():
  w = settling_world()
  w.cs.steeringPressed, w.cs.steeringTorque = True, -400.0  # right: toward the new lane centre
  w.step(10)
  assert all(r.settling for r in w.rows[-10:])
  assert w.alc.settle_plan is None  # follows the car, plans again when the driver lets go
  w.cs.steeringPressed, w.cs.steeringTorque = False, 0.0
  w.step(round(alc_mod.DRIVER_PUSH_HOLD_TIME / DT_MDL) + 1)
  assert w.alc.settling and w.alc.settle_plan is not None


def test_tremor_does_not_end_it():
  w = settling_world()
  for i in range(40):  # 412 changing sign every model frame (50 ms)
    w.cs.steeringTorque = 412.0 if i % 2 else -412.0
    w.step()
  assert w.alc.settle_end != "driver"


@pytest.mark.parametrize("carry,ends", [(0.3, False), (0.6, True)])
def test_push_from_before_the_crossing(carry, ends):
  # drive 000007d1 20:02:12: the driver pushed to the line before the late start; a push carried over the crossing counts
  # only once it goes on more than SETTLE_HAND_CARRY_TIME past it
  w = World(p=-W / 2 + 0.15)
  w.seconds(2.0)
  w.on_start = lambda w_: (setattr(w_, "target", -W), setattr(w_, "prob", 0.9))
  w.blinker("left")
  w.cs.steeringPressed, w.cs.steeringTorque = True, 300.0  # the nudge, held
  crossed = None
  for _ in range(int(4.0 / DT_MDL)):
    w.step()
    if crossed is None and w.alc.settling:
      crossed = len(w.rows)
    if crossed is not None and (len(w.rows) - crossed) * DT_MDL >= carry:
      w.cs.steeringPressed, w.cs.steeringTorque = False, 0.0
  assert crossed is not None
  assert (w.alc.settle_end == "driver") == ends


def test_lines_not_seen_no_settle():
  # drive 000007d1 19:56:42: the lane lines at 0.01-0.05 (laneLineProbs); no start without both lines of the new lane seen
  w = begin(target=FAR - 0.6)
  w.probs = [0.9, 0.05, 0.05, 0.9]
  for _ in range(int(6.0 / DT_MDL)):
    w.step()
  assert any(r.crossed for r in w.rows) and not any(r.settling for r in w.rows)


def test_new_lane_lost_ends_it_and_joins():
  # the new lane matched to no model lane for more than SETTLE_LOST_S (and the model's own lane not seen): the settle ends and
  # goes over to the model's curvature
  w = settling_world()
  w.line_offset, w.probs = 1.2, [0.9, 0.3, 0.3, 0.9]  # beyond RETURN_TRACK_GATE from the followed lane, its lines not seen
  w.step(alc_mod.SETTLE_LOST_FRAMES)
  assert w.alc.settling
  w.step(2)
  assert not w.alc.settling and w.alc.settle_end == "lost"
  w.line_offset, w.probs = 0.0, [0.9] * 4
  w.step(30)
  assert all(not r.settling for r in w.rows[-30:])
  per = curvature_per_degree(w.alc.vm, w.v)
  steps = [abs(b.sent - a.sent) for a, b in zip(w.rows[-32:], w.rows[-31:], strict=False) if b.b]
  assert all(s <= RETURN_PROFILES["urgent"].rate_deg_s * DT_MDL * per + 1e-9 for s in steps)


def test_new_lane_estimate_jump_after_the_relabel_keeps_it():
  # drive 000007d1 20:02:13.37-13.42: right after the relabel the model's lines moved 0.5 m in a frame; with the car between
  # the model's own lane lines (seen) that lane is the new lane, the settle goes on
  w = settling_world()
  w.line_offset = 0.6
  w.step(alc_mod.SETTLE_LOST_FRAMES + 5)
  assert w.alc.settling and w.alc.settle_lane.pair == (1, 2)


def test_turn_signal_again_ends_it():
  w = settling_world()
  w.blinker(None)
  w.step()
  assert w.alc.settling
  w.blinker("left")
  w.step()
  assert not w.alc.settling and w.alc.settle_end == "blinker"


def test_new_lane_change_is_unchanged_by_the_settle():
  # the same scripted motion with and without (a): the DesireHelper states and the next lane change are the same
  def run(target):
    w = World(p=0.2)
    w.seconds(2.0, move=False)
    w.on_start = lambda w_: setattr(w_, "prob", 0.9)
    w.blinker("left")
    w.target = target
    out = []
    path = list(np.arange(0.2, -W, -0.08)) + [-W] * 30
    for i, p in enumerate(path + [-W] * 80):
      w.p = p
      if i == len(path):
        w.prob = 0.0
      if i == len(path) + 25:
        w.blinker(None)
      if i == len(path) + 27:
        w.blinker("left")  # again: a new lane change from the new lane
      w.step(move=False)
      out.append((w.dh.lane_change_state, w.dh.lane_change_direction, w.dh.desire, round(w.dh.lane_change_timer, 6)))
    return w, out
  with_settle, a = run(FAR - 0.6)
  without, b = run(-W)
  assert any(r.settling for r in with_settle.rows) and not any(r.settling for r in without.rows)
  assert a == b
  starts = [i for i in range(1, len(a)) if a[i][0] == LCS.laneChangeStarting and a[i - 1][0] != LCS.laneChangeStarting]
  assert len(starts) == 2


@pytest.mark.parametrize("p0", [-0.8, -0.3, 0.2])  # 1.0, 1.5 and 2.0 m from the line
def test_normal_lane_change_frame_for_frame_as_before(p0):
  # the model settles at the new lane centre: no settle state and no settle curvature in any frame (modeld sends what it sent)
  w = lane_change(p0=p0, target=-W, seconds=10.0)
  assert any(r.crossed for r in w.rows)
  assert all(not r.settling and not r.b and r.state not in SETTLE for r in w.rows)


def test_return_before_crossing_frame_for_frame_as_before():
  w = begin()
  for _ in range(80):
    w.step()
    if w.started_at is not None and w.p < -0.8 and not w.alc.returning:
      w.cs.leftBlindspot = True  # a car in the blind spot before crossing: cancel and return
  assert any(r.ret for r in w.rows) and not any(r.crossed for r in w.rows)
  assert all(not r.settling and r.state not in SETTLE for r in w.rows)


def test_no_lane_change_frame_for_frame_as_before():
  w = World()
  w.seconds(10.0)
  w.cc.latActive = False
  w.seconds(2.0)
  assert all(not r.settling and not r.b for r in w.rows)


def test_steering_off_ends_it():
  w = settling_world()
  w.cc.latActive = False  # steering off while settling ends it
  w.step()
  assert not w.alc.settling and w.alc.settle_end == "stopped"
  assert w.alc.settle_curvature(w.model(), w.v, w.last) is None


def test_nudge_mode_lane_change_gets_it_too():
  # steering.lane_change_mode 1 (the nudge): watched after the start on cars with a blind-spot monitor, so it settles too
  w = lane_change(target=FAR - 0.6, nudge=True, mode=MODE_NUDGE, beyond_until=3.5, seconds=8.0)
  assert settle_rows(w)


def test_lane_centering_waits_while_settling():
  # lane_centering reads AutoLaneChange.settling like returning, and holds LANE_CHANGE_HOLD_S after it (then ramps in)
  w = World()
  m = w.model()
  model = SimpleNamespace(meta=SimpleNamespace(desireState=[0.0] * 8, kovaTurnSignal=custom.KovaTurnSignal.none),
                          laneLines=m.laneLines, laneLineProbs=[0.9] * 4, position=m.position, action=m.action)
  sm = {"carControl": SimpleNamespace(latActive=True)}
  lcn = LaneCentering(setting=1)
  alc = SimpleNamespace(active_dir=LCD.none, returning=False, settling=True)
  lcn.update_modeld(sm, model, w.cs, LCS.off, alc, w.v)
  assert lcn.reason == "returning"
  alc.settling = False
  lcn.update_modeld(sm, model, w.cs, LCS.off, alc, w.v)
  assert lcn.reason == "lane_change_hold"
