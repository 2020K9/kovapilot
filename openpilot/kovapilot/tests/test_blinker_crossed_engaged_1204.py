"""A turn signal that has already taken the car into the next lane while openpilot is engaged changes no lane again
(kova_crossblinker_1204; janpoo 2026-12-04 22:27 question '크루즈가 켜진 채 손으로 옆 차로에 넘어간 뒤 깜빡이를 켜 두면, 한
차로 더 자동으로 갈까요?', 22:32:52 'A', plan 22:40:02 'A 로 하자').

1. Engaged, with the signal waiting in preLaneChange (a blind-spot warning or the start delay holding the automatic start),
   the driver crosses into the next lane by hand with the signal still on: that signal starts no automatic lane change
   any more (block_reason 'used'); before, about 2 s after the warning went off it took the car one lane more.
2. The nudge that way, the signal off and on again (a new signal) and an automatic lane change the signal started
   (used) are unchanged.
3. Back in the original lane (the model relabelling the lines back and the car centre CROSSED_PAST inside the line it
   crossed) the signal is judged again: blinker_crossed clears, used does not; engaging after that (the renew of
   kova_blinkerresume_1204) judges it as a new signal too.
Everything else is as before: BaseAutoLaneChange below is the lane change of f8bc47ed9 (blinker_crossed set as before,
never cleared before the signal goes off, read only by the renew on engaging) and the tests compare frame by frame.
"""
import random
from types import SimpleNamespace

import pytest

from openpilot.cereal import custom, log
from openpilot.common.realtime import DT_MDL
from openpilot.kovapilot.config.personality_weights import LANE_CHANGE_START_DELAY_S
from openpilot.kovapilot.lateral.auto_lane_change import (BLINDSPOT_CLEAR_TIME, CROSSED_JUMP, CROSSED_PAST, MODE_AUTO,
                                                         MODE_NUDGE, MODE_OFF, AutoLaneChange, lane_centre_offset)
from openpilot.kovapilot.tests.test_auto_lane_change import LANE_WIDTH, car_params, lane, no_tracks, random_world
from openpilot.selfdrive.controls.lib.desire_helper import DesireHelper

LCS = log.LaneChangeState
LCD = log.LaneChangeDirection
DM = log.DriverMonitoringState
KDM = custom.KovaDriverMonitoring  # kova_up10_1215 5부 B: the off reason is in kovaDriverMonitoring
P = log.LongitudinalPersonality
KPH = 1 / 3.6
START_DELAY = LANE_CHANGE_START_DELAY_S[P.standard]


class BaseAutoLaneChange(AutoLaneChange):
  """The lane change before kova_crossblinker_1204 (f8bc47ed9): blinker_crossed is set by the model relabelling the lines
  towards the blinker side or the car centre CROSSED_PAST over that line (and by track_crossing), is never cleared before
  the signal goes off or changes side, and only the renew on engaging reads it (block_reason does not)."""

  def watch_blinker_crossing(self, model) -> None:
    if getattr(model, "laneLines", None) is None:
      return
    offset = lane_centre_offset(model)
    if offset is None:
      return
    towards = -1.0 if self.blinker_dir == LCD.left else 1.0
    jumped = self.blinker_prev_offset is not None and (offset - self.blinker_prev_offset) * towards > CROSSED_JUMP
    line = model.laneLines[2 if towards > 0 else 1]
    past = len(line.y) > 0 and float(line.y[0]) * towards < -CROSSED_PAST
    if jumped or past:
      self.blinker_crossed = True
    self.blinker_prev_offset = offset

  def block_reason(self, direction) -> str:
    crossed, self.blinker_crossed = self.blinker_crossed, False
    try:
      return super().block_reason(direction)
    finally:
      self.blinker_crossed = crossed


class World:
  """DesireHelper + AutoLaneChange at the model rate: a Hyundai with a blind-spot monitor and radar (no radar objects),
  engaged unless the test says otherwise, always-on steering (latActive) throughout. The car is `offset` m right of the
  centre of the lane it started in; the model calls `lane` (0 = that lane, -1 the next on the left) its current lane."""

  def __init__(self, alc_class=AutoLaneChange, mode=MODE_AUTO, kph=80.0, engaged=True):
    self.alc = alc_class(car_params(True, radar=True), mode=mode)
    self.dh = DesireHelper()
    self.cs = SimpleNamespace(vEgo=kph * KPH, leftBlinker=False, rightBlinker=False, steeringPressed=False, steeringTorque=0.0,
                              leftBlindspot=False, rightBlindspot=False, blindspotFresh=True, brakePressed=False,
                              cruiseState=SimpleNamespace(available=True))
    self.cc = SimpleNamespace(enabled=engaged, latActive=True)
    self.dm = SimpleNamespace(disableReason=KDM.DisableReason.none, alertLevel=DM.AlertLevel.none)
    self.sd = SimpleNamespace(personality=P.standard)
    self.offset = 0.0
    self.lane = 0
    self.lane_change_prob = 0.0
    self.frames = []
    self.seconds(BLINDSPOT_CLEAR_TIME + 0.5)
    self.frames = []

  def model(self):
    o = self.offset - self.lane * LANE_WIDTH
    ys = [(-1.5 * LANE_WIDTH - o), (-0.5 * LANE_WIDTH - o), (0.5 * LANE_WIDTH - o), (1.5 * LANE_WIDTH - o)]
    return SimpleNamespace(laneLines=[lane(y) for y in ys], laneLineProbs=[0.9] * 4,
                           roadEdges=[lane(ys[0] - 0.5), lane(ys[3] + 0.5)])

  def step(self, n=1):
    for _ in range(n):
      sm = {"carState": self.cs, "carControl": self.cc, "driverMonitoringState": self.dm, "kovaDriverMonitoring": self.dm, "radarTracks": no_tracks(),
            "selfdriveState": self.sd}
      self.alc.update(sm, self.model(), self.dh.lane_change_state, self.lane_change_prob)
      self.dh.update(self.cs, self.cc.latActive, self.lane_change_prob, self.alc)
      state = self.alc.publish_state(self.dh.lane_change_state)
      reason = self.alc.block_reason(self.alc.blinker_dir) if self.dh.lane_change_state == LCS.preLaneChange else ""
      self.frames.append((self.dh.lane_change_state, self.dh.lane_change_direction, self.dh.desire,
                          round(self.dh.lane_change_timer, 6), state, reason, self.alc.returning, self.alc.active_auto))

  def seconds(self, t):
    self.step(int(round(t / DT_MDL)))

  def blinker(self, side):
    self.cs.leftBlinker, self.cs.rightBlinker = side == "left", side == "right"

  def blindspot(self, side, on):
    setattr(self.cs, f"{side}Blindspot", on)

  def move(self, to, seconds, torque=0.0, pressed=False, push_part=1.0, relabel=0.0):
    """The car goes to `to` in `seconds`; the driver torque (left positive) with steeringPressed for the first push_part
    of it, none after (no counter-steer). The model relabels the lines to the lane the car goes into `relabel` m after
    the car centre crosses the line on the way (< 0: that far before it)."""
    start = self.offset
    d = 1 if to > start else -1
    n = int(round(seconds / DT_MDL))
    for i in range(n):
      self.offset = start + (to - start) * (i + 1) / n
      line = self.lane * LANE_WIDTH + d * LANE_WIDTH / 2
      if (self.offset - line) * d > relabel:
        self.lane += d
      push = i < n * push_part
      self.cs.steeringPressed = pressed and push
      self.cs.steeringTorque = torque if push else 0.0
      self.step()
    self.cs.steeringPressed, self.cs.steeringTorque = False, 0.0

  def starts(self, mark=0):
    """(model frames after mark, automatic) of every laneChangeStarting edge from mark on."""
    out = []
    for i in range(max(mark, 1), len(self.frames)):
      if self.frames[i][0] == LCS.laneChangeStarting and self.frames[i - 1][0] != LCS.laneChangeStarting:
        out.append((i - mark, self.frames[i][7]))
    return out

  def first_start(self, mark=0):
    s = self.starts(mark)
    return s[0][0] if s else None


def sign(side):
  return -1.0 if side == "left" else 1.0


def torque(side, amount=300.0):
  return amount if side == "left" else -amount


def cross_while_waiting(w, side, relabel=0.0, to=None):
  """The blind spot holds the signal in preLaneChange; the driver crosses by hand (torque towards it with steeringPressed
  for the first 60 %, then lets go), the warning goes off after it."""
  w.blinker(side)
  w.blindspot(side, True)
  w.seconds(0.5)
  waiting = "blindspot" if w.cc.enabled else "not_engaged"
  assert w.dh.lane_change_state == LCS.preLaneChange and w.frames[-1][5] == waiting
  w.move(sign(side) * (LANE_WIDTH if to is None else to), 3.0, torque(side), pressed=True, push_part=0.6, relabel=relabel)
  w.seconds(0.5)
  w.blindspot(side, False)


def fresh_signal_start():
  """Model frames from a turn signal coming on (engaged, the side clear) to the automatic start."""
  w = World()
  w.blinker("left")
  w.seconds(3.0)
  return w.first_start()


# ---- 1. crossed by hand while waiting: no automatic lane change with that signal

@pytest.mark.parametrize("side", ["left", "right"])
@pytest.mark.parametrize("kph", [50.0, 80.0, 100.0])
def test_crossed_by_hand_while_waiting_starts_no_lane_change(side, kph):
  new, base = World(kph=kph), World(BaseAutoLaneChange, kph=kph)
  for w in (new, base):
    cross_while_waiting(w, side)
  mark = len(new.frames)
  for w in (new, base):
    w.seconds(4 * (BLINDSPOT_CLEAR_TIME + START_DELAY))
  # before: the automatic start into the lane after it about 2 s after the warning went off
  assert base.first_start(mark) * DT_MDL == pytest.approx(BLINDSPOT_CLEAR_TIME, abs=0.1) and base.starts(mark)[0][1]
  assert new.first_start(mark) is None
  assert new.dh.lane_change_state == LCS.preLaneChange and new.frames[-1][5] == "used"
  assert new.alc.blinker_crossed and not new.alc.used


@pytest.mark.parametrize("side", ["left", "right"])
@pytest.mark.parametrize("relabel", [0.5, -0.4])
def test_crossed_with_a_late_or_early_relabel_starts_no_lane_change(side, relabel):
  # the model relabelling the lines 0.5 m after the line (the car centre CROSSED_PAST over it first) or 0.4 m before it
  w = World()
  cross_while_waiting(w, side, relabel=relabel)
  mark = len(w.frames)
  w.seconds(4 * (BLINDSPOT_CLEAR_TIME + START_DELAY))
  assert w.first_start(mark) is None and w.frames[-1][5] == "used"


@pytest.mark.parametrize("side", ["left", "right"])
def test_centre_over_the_line_without_a_relabel_starts_no_lane_change(side):
  # the car centre 0.5 m over the line, the model not relabelling: crossed as well
  w = World()
  cross_while_waiting(w, side, relabel=1.0, to=LANE_WIDTH / 2 + 0.5)
  assert w.lane == 0
  mark = len(w.frames)
  w.seconds(4 * (BLINDSPOT_CLEAR_TIME + START_DELAY))
  assert w.first_start(mark) is None and w.frames[-1][5] == "used"


@pytest.mark.parametrize("side", ["left", "right"])
def test_crossed_by_hand_within_the_start_delay_starts_no_lane_change(side):
  # nothing on the side; the driver crosses by hand within the start delay without the nudge (steeringPressed false)
  new, base = World(), World(BaseAutoLaneChange)
  for w in (new, base):
    w.blinker(side)
    w.move(sign(side) * LANE_WIDTH, 0.6)
    w.seconds(5.0)
  assert base.first_start() is not None and base.starts()[0][1]  # before: at the start delay, into the lane after
  assert new.first_start() is None and new.frames[-1][5] == "used"


@pytest.mark.parametrize("side", ["left", "right"])
def test_staying_in_the_new_lane_stays_crossed(side):
  # moving about in the new lane (also over its centre towards the original lane, not over the crossed line) keeps it
  w = World()
  cross_while_waiting(w, side)
  for to in (0.6, 1.2, 0.0, 1.4, 0.8):
    w.move(sign(side) * LANE_WIDTH + sign(side) * -to, 1.0)
  w.seconds(4.0)
  assert w.alc.blinker_crossed and w.first_start() is None


@pytest.mark.parametrize("side", ["left", "right"])
def test_two_lanes_over_and_one_back_stays_crossed(side):
  w = World()
  cross_while_waiting(w, side)
  w.move(sign(side) * 2 * LANE_WIDTH, 3.0)
  w.move(sign(side) * LANE_WIDTH, 3.0)
  w.seconds(4.0)
  assert w.lane == int(sign(side)) and w.alc.blinker_crossed and w.first_start() is None


# ---- 2. the signal off and on again, the nudge, an automatic lane change that crossed: as before

@pytest.mark.parametrize("side", ["left", "right"])
def test_signal_off_and_on_again_is_judged_anew(side):
  w = World()
  cross_while_waiting(w, side)
  w.seconds(3.0)
  w.blinker(None)
  w.step()
  assert not w.alc.blinker_crossed and w.dh.lane_change_state == LCS.off
  mark = len(w.frames)
  w.blinker(side)
  w.seconds(3.0)
  assert w.first_start(mark) == fresh_signal_start() and w.starts(mark)[0][1]


@pytest.mark.parametrize("side", ["left", "right"])
def test_nudge_after_crossing_is_unchanged(side):
  new, base = World(), World(BaseAutoLaneChange)
  for w in (new, base):
    cross_while_waiting(w, side)
    w.cs.steeringPressed, w.cs.steeringTorque = True, torque(side)
    w.seconds(4.0)
    w.cs.steeringPressed, w.cs.steeringTorque = False, 0.0
    w.seconds(1.0)
  assert new.starts() == base.starts() and new.starts() and not new.starts()[0][1]  # the same frame, by the nudge


@pytest.mark.parametrize("side", ["left", "right"])
def test_nudge_with_the_blind_spot_still_on_is_unchanged(side):
  # the nudge needs the side clear as before, also after crossing
  new, base = World(), World(BaseAutoLaneChange)
  for w in (new, base):
    w.blinker(side)
    w.blindspot(side, True)
    w.seconds(0.5)
    w.move(sign(side) * LANE_WIDTH, 3.0, torque(side), pressed=True)
    w.cs.steeringPressed, w.cs.steeringTorque = True, torque(side)
    w.seconds(2.0)
  assert new.starts() == base.starts() == []


@pytest.mark.parametrize("side", ["left", "right"])
def test_automatic_lane_change_that_crossed_is_unchanged(side):
  new, base = World(), World(BaseAutoLaneChange)
  for w in (new, base):
    w.blinker(side)
    w.seconds(1.2)
    w.lane_change_prob = 0.9
    w.move(sign(side) * LANE_WIDTH, 3.0)
    w.lane_change_prob = 0.0
    w.seconds(6.0)
  assert new.frames == base.frames and len(new.starts()) == 1 and new.alc.used


@pytest.mark.parametrize("side", ["left", "right"])
def test_automatic_lane_change_then_back_by_hand_stays_used(side):
  # back in the original lane by hand after an automatic lane change: blinker_crossed clears, used stays (DesireHelper
  # waits for the signal off and on again anyway)
  new, base = World(), World(BaseAutoLaneChange)
  for w in (new, base):
    w.blinker(side)
    w.seconds(1.2)
    w.lane_change_prob = 0.9
    w.move(sign(side) * LANE_WIDTH, 3.0)
    w.lane_change_prob = 0.0
    w.seconds(2.0)
    w.move(0.0, 3.0)
    w.seconds(3.0)
  assert new.frames == base.frames and new.alc.used and not new.alc.blinker_crossed


# ---- 3. back in the original lane: judged again

@pytest.mark.parametrize("side", ["left", "right"])
@pytest.mark.parametrize("relabel", [0.0, 0.5, -0.4])
def test_back_in_the_original_lane_is_judged_again(side, relabel):
  new, base = World(), World(BaseAutoLaneChange)
  for w in (new, base):
    w.blinker(side)
    w.blindspot(side, True)
    w.seconds(0.5)
    w.move(sign(side) * LANE_WIDTH, 3.0, torque(side), pressed=True, push_part=0.6, relabel=relabel)
    w.seconds(1.0)
  assert new.alc.blinker_crossed and new.frames[-1][5] == "used"
  for w in (new, base):
    w.move(0.0, 3.0, relabel=relabel)  # back by hand without steeringPressed (with it, it cancels: below)
    w.seconds(0.5)
  assert not new.alc.blinker_crossed and base.alc.blinker_crossed and new.lane == 0
  mark = len(new.frames)
  for w in (new, base):
    w.blindspot(side, False)
    w.seconds(6.0)
  # the signal waits for the side lane and starts as before (the start delay counted from the signal coming on)
  assert new.frames[mark:] == base.frames[mark:]
  assert new.first_start(mark) * DT_MDL == pytest.approx(BLINDSPOT_CLEAR_TIME, abs=0.1) and new.starts(mark)[0][1]


@pytest.mark.parametrize("side", ["left", "right"])
def test_back_after_the_centre_went_over_without_a_relabel_is_judged_again(side):
  new, base = World(), World(BaseAutoLaneChange)
  for w in (new, base):
    w.blinker(side)
    w.blindspot(side, True)
    w.seconds(0.5)
    w.move(sign(side) * (LANE_WIDTH / 2 + 0.5), 2.0, torque(side), pressed=True, push_part=0.6, relabel=1.0)
    w.seconds(0.5)
  assert new.lane == 0 and new.alc.blinker_crossed and new.frames[-1][5] == "used"
  for w in (new, base):
    w.move(sign(side) * (LANE_WIDTH / 2 - 0.2), 1.0, relabel=1.0)
  assert new.alc.blinker_crossed  # the car centre 0.2 m inside the line: not back yet (CROSSED_PAST)
  for w in (new, base):
    w.move(0.0, 2.0, relabel=1.0)
  assert not new.alc.blinker_crossed
  mark = len(new.frames)
  for w in (new, base):
    w.blindspot(side, False)
    w.seconds(4.0)
  assert new.frames[mark:] == base.frames[mark:] and new.starts(mark) and new.starts(mark)[0][1]


@pytest.mark.parametrize("side", ["left", "right"])
def test_back_with_the_wheel_against_the_signal_cancels_as_before(side):
  # steering back with steeringPressed against the signal cancels it (as before): no start with that signal either way
  new, base = World(), World(BaseAutoLaneChange)
  for w in (new, base):
    cross_while_waiting(w, side)
    w.move(0.0, 3.0, -torque(side), pressed=True, push_part=0.6)
    w.seconds(5.0)
  assert new.starts() == base.starts() == []
  assert new.frames[-1][5] == base.frames[-1][5] == "cancelled"


@pytest.mark.parametrize("side", ["left", "right"])
def test_engaging_after_crossing_and_coming_back_is_judged_anew(side):
  # not engaged (always-on steering): crossed by hand and back, then SET / RES with the signal on (the renew of
  # kova_blinkerresume_1204) judges the signal as a new one; before, it stayed 'used'
  new, base = World(engaged=False), World(BaseAutoLaneChange, engaged=False)
  for w in (new, base):
    cross_while_waiting(w, side)
    w.move(0.0, 3.0)
    w.seconds(2.0)
  mark = len(new.frames)
  for w in (new, base):
    w.cc.enabled = True
    w.seconds(4.0)
  assert base.first_start(mark) is None and base.frames[-1][5] == "used"
  assert new.first_start(mark) == fresh_signal_start() and new.starts(mark)[0][1]


@pytest.mark.parametrize("side", ["left", "right"])
def test_engaging_while_still_over_there_is_unchanged(side):
  # the renew of kova_blinkerresume_1204 with the signal still in the next lane: 'used' as before, frame by frame
  new, base = World(engaged=False), World(BaseAutoLaneChange, engaged=False)
  for w in (new, base):
    cross_while_waiting(w, side)
    w.seconds(2.0)
    w.cc.enabled = True
    w.seconds(4.0)
  assert new.frames == base.frames and new.starts() == [] and new.frames[-1][5] == "used"


# ---- 4. everything else frame by frame as before

@pytest.mark.parametrize("side", ["left", "right"])
@pytest.mark.parametrize("case", ["no_signal", "main_off", "setting_off", "nudge_setting"])
def test_without_a_judged_automatic_start_unchanged(side, case):
  kwargs = {"setting_off": {"mode": MODE_OFF}, "nudge_setting": {"mode": MODE_NUDGE}}.get(case, {})
  new, base = World(**kwargs), World(BaseAutoLaneChange, **kwargs)
  for w in (new, base):
    if case == "main_off":
      w.cs.cruiseState.available = False
    w.blinker(None if case == "no_signal" else side)
    w.blindspot(side, True)
    w.seconds(0.5)
    w.move(sign(side) * LANE_WIDTH, 3.0, torque(side), pressed=True, push_part=0.6)
    w.blindspot(side, False)
    w.seconds(5.0)
  assert new.frames == base.frames


@pytest.mark.parametrize("side", ["left", "right"])
@pytest.mark.parametrize("case", ["delay", "blind_spot_wait", "brake_cancel", "blind_spot_cancel", "late_start_settle",
                                  "signal_off_before_start", "disengaged"])
def test_lane_changes_that_do_not_cross_by_hand_are_unchanged(side, case):
  new, base = World(), World(BaseAutoLaneChange)
  for w in (new, base):
    if case == "late_start_settle":
      w.offset = sign(side) * (LANE_WIDTH / 2 - 0.15)  # 0.15 m from the line (the new-lane settle (c))
      w.seconds(1.0)
    w.blinker(side)
    if case == "blind_spot_wait":
      w.blindspot(side, True)
      w.seconds(3.0)
      w.blindspot(side, False)
    if case == "signal_off_before_start":
      w.seconds(0.5)
      w.blinker(None)
      w.seconds(2.0)
      continue
    if case == "disengaged":
      w.cc.enabled = False
    w.seconds(BLINDSPOT_CLEAR_TIME + 0.2 if case == "blind_spot_wait" else 1.2)
    w.lane_change_prob = 0.9
    if case in ("brake_cancel", "blind_spot_cancel"):
      w.move(sign(side) * 0.8, 0.8)
      if case == "brake_cancel":
        w.cs.brakePressed = True
      else:
        w.blindspot(side, True)
      w.step()
      w.cs.brakePressed = False
      w.lane_change_prob = 0.0
      w.move(0.0, 2.0)
      w.seconds(4.0)
      continue
    w.move(sign(side) * (LANE_WIDTH + 0.6), 3.0)
    w.lane_change_prob = 0.0
    w.move(sign(side) * LANE_WIDTH, 2.0)
    w.seconds(3.0)
  assert new.frames == base.frames
  if case not in ("signal_off_before_start", "disengaged"):
    assert new.starts()


def _smooth_rows(seed, frames=4000):
  """A random drive whose car never crosses a line nor comes CROSSED_OFFSET off its lane centre (within 0.45 m, small
  steps): no relabel, no CROSSED_PAST, no crossing by track_crossing."""
  rng = random.Random(seed)
  rows = []
  cs = {"vEgo": 20.0, "leftBlinker": False, "rightBlinker": False, "steeringPressed": False, "steeringTorque": 0.0,
        "leftBlindspot": False, "rightBlindspot": False, "blindspotFresh": True, "brakePressed": False,
        "cruiseState": SimpleNamespace(available=True)}
  lat, prob, engaged, offset = True, 0.0, True, 0.0
  for _ in range(frames):
    if rng.random() < 0.03:
      cs["leftBlinker"], cs["rightBlinker"] = rng.choice([(False, False), (True, False), (False, True), (True, True)])
    if rng.random() < 0.05:
      cs["steeringPressed"] = rng.random() < 0.3
      cs["steeringTorque"] = rng.uniform(-400, 400)
    if rng.random() < 0.03:
      cs["leftBlindspot"], cs["rightBlindspot"] = rng.random() < 0.3, rng.random() < 0.3
    if rng.random() < 0.02:
      cs["vEgo"] = rng.uniform(0, 35)
    if rng.random() < 0.01:
      lat = rng.random() < 0.9
    if rng.random() < 0.01:
      engaged = rng.random() < 0.8
    if rng.random() < 0.05:
      prob = rng.choice([0.0, 0.01, 0.5, 0.9])
    cs["brakePressed"] = rng.random() < 0.01
    offset = max(-0.45, min(0.45, offset + rng.uniform(-0.05, 0.05)))
    rows.append((SimpleNamespace(**cs), lat, prob, engaged, offset))
  return rows


def _lockstep(rows, mode):
  """Run the new and the base lane change side by side; return (frames new, frames base, the first frame index where
  they differ or None, the two AutoLaneChange objects at that frame: (blinker_crossed, used, renewed) each)."""
  out = {}
  alcs = {"new": AutoLaneChange(car_params(True), mode=mode), "base": BaseAutoLaneChange(car_params(True), mode=mode)}
  dhs = {"new": DesireHelper(), "base": DesireHelper()}
  frames = {"new": [], "base": []}
  first = None
  for i, (cs, lat, prob, engaged, offset) in enumerate(rows):
    sm = {"carState": cs, "carControl": SimpleNamespace(enabled=engaged, latActive=lat),
          "driverMonitoringState": SimpleNamespace(disableReason=KDM.DisableReason.none, alertLevel=DM.AlertLevel.none),
          "kovaDriverMonitoring": SimpleNamespace(disableReason=KDM.DisableReason.none)}
    o = offset
    ys = [(-1.5 * LANE_WIDTH - o), (-0.5 * LANE_WIDTH - o), (0.5 * LANE_WIDTH - o), (1.5 * LANE_WIDTH - o)]
    m = SimpleNamespace(laneLines=[lane(y) for y in ys], laneLineProbs=[0.9] * 4, roadEdges=[lane(ys[0] - 0.5), lane(ys[3] + 0.5)])
    for k in ("new", "base"):
      alc, dh = alcs[k], dhs[k]
      alc.update(sm, m, dh.lane_change_state, prob)
      dh.update(cs, lat, prob, alc)
      reason = alc.block_reason(alc.blinker_dir) if dh.lane_change_state == LCS.preLaneChange else ""
      frames[k].append((dh.lane_change_state, dh.lane_change_direction, dh.desire, round(dh.lane_change_timer, 6),
                        alc.publish_state(dh.lane_change_state), reason, alc.returning))
    if first is None and frames["new"][-1] != frames["base"][-1]:
      first = i
      out = {k: (alcs[k].blinker_crossed, alcs[k].used, alcs[k].renewed) for k in alcs}
  return frames["new"], frames["base"], first, out


@pytest.mark.parametrize("seed", range(5))
@pytest.mark.parametrize("mode", [MODE_NUDGE, MODE_AUTO])
def test_random_drives_that_never_cross_are_unchanged(seed, mode):
  new, base, first, _ = _lockstep(_smooth_rows(seed), mode)
  assert first is None and new == base
  assert {f[0] for f in new} >= {LCS.off, LCS.preLaneChange, LCS.laneChangeStarting}


@pytest.mark.parametrize("seed", range(5))
@pytest.mark.parametrize("mode", [MODE_NUDGE, MODE_AUTO])
def test_random_drives_change_only_from_a_crossed_signal(seed, mode):
  # the random world of test_auto_lane_change (the model relabelling often): the first difference is a signal that has
  # crossed blocking the automatic start (new: blinker_crossed, not used) or the renew of a signal that came back
  new, base, first, at = _lockstep(random_world(seed), mode)
  if first is None:
    return
  crossed_block = at["new"][0] and not at["new"][1] and new[first][5] == "used" and base[first][5] != "used"
  # engaging with that signal on after it came back (a crossing again in the same frame may mark it again after the
  # renew, which comes first in update)
  renew_after_back = at["new"][2] and not at["base"][2] and at["base"][0]
  assert crossed_block or renew_after_back, (first, new[first], base[first], at)
