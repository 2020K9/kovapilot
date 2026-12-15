"""KOVA cluster lane lines and lane change icons (kovapilot/hud/lane_display.py, kova_cluster_1129, janpoo 11/29 17:44):
gray when the model does not see the line, white when it does, green with the lane change icon when a lane change to that
side would be allowed now (the nudge checks of DesireHelper with the KOVA lane change mode).

KOVA: 계기판 차선 회색·흰색·초록과 차선 변경 아이콘."""
from types import SimpleNamespace

from openpilot.cereal import log
from openpilot.kovapilot.bridges.always_lateral_runtime import NOT_LATERAL_EVENTS
from openpilot.kovapilot.hud.lane_display import LANE_HIDE_PROB, LANE_SHOW_PROB, LaneLineDisplay, lane_change_available
from openpilot.kovapilot.lateral.auto_lane_change import MODE_AUTO, MODE_NUDGE, MODE_OFF
from openpilot.kovapilot.tests.test_auto_lane_change import Drive
from openpilot.selfdrive.controls.lib.desire_helper import LANE_CHANGE_SPEED_MIN

LCD = log.LaneChangeDirection
EventName = log.OnroadEvent.EventName


def test_thresholds():
  assert (LANE_SHOW_PROB, LANE_HIDE_PROB) == (0.5, 0.4)


def test_lane_line_hysteresis():
  lanes = LaneLineDisplay()
  assert lanes.update([0.9, 0.1, 0.1, 0.9]) == (False, False)  # only the lines next to the car count (1 left, 2 right)
  assert lanes.update([0.0, 0.5, 0.6, 0.0]) == (True, True)
  assert lanes.update([0.0, 0.45, 0.41, 0.0]) == (True, True)  # in between: kept
  assert lanes.update([0.0, 0.39, 0.45, 0.0]) == (False, True)
  assert lanes.update([0.0, 0.45, 0.2, 0.0]) == (False, False)
  assert lanes.update([0.0, 0.49, 0.2, 0.0]) == (False, False)
  assert lanes.update([0.0, 0.5, 0.2, 0.0]) == (True, False)
  assert lanes.update([]) == (False, False)  # no model output


class FakeAlc:
  def __init__(self, disabled=False, judged=True, reason="", radar=False, rear=False, speed_min=LANE_CHANGE_SPEED_MIN):
    self.disabled, self._judged, self.reason, self.radar, self.rear, self.min = disabled, judged, reason, radar, rear, speed_min

  def lane_change_disabled(self):
    return self.disabled

  def speed_min(self, default):
    return min(default, self.min)

  def radar_occupied(self, direction):
    return self.radar

  def rear_cell_occupied(self, direction):
    return self.rear

  def judged(self):
    return self._judged

  def side_reason(self, direction):
    return self.reason


def cs(v=25.0, left_blindspot=False, right_blindspot=False):
  return SimpleNamespace(vEgo=v, leftBlindspot=left_blindspot, rightBlindspot=right_blindspot)


def test_available_conditions():
  assert lane_change_available(FakeAlc(), cs(), LCD.left)
  assert lane_change_available(FakeAlc(), cs(), LCD.right)
  assert not lane_change_available(FakeAlc(), cs(), LCD.none)
  assert not lane_change_available(None, cs(), LCD.left)
  assert not lane_change_available(FakeAlc(disabled=True), cs(), LCD.left)  # lane change mode 0
  assert not lane_change_available(FakeAlc(), cs(v=LANE_CHANGE_SPEED_MIN - 0.1), LCD.left)
  assert lane_change_available(FakeAlc(), cs(v=LANE_CHANGE_SPEED_MIN), LCD.left)
  assert lane_change_available(FakeAlc(speed_min=5.0), cs(v=6.0), LCD.left)  # the automatic mode lowers the minimum
  assert not lane_change_available(FakeAlc(), cs(left_blindspot=True), LCD.left)
  assert lane_change_available(FakeAlc(), cs(left_blindspot=True), LCD.right)
  assert not lane_change_available(FakeAlc(), cs(right_blindspot=True), LCD.right)
  assert not lane_change_available(FakeAlc(radar=True), cs(), LCD.left)
  assert not lane_change_available(FakeAlc(rear=True), cs(), LCD.right)
  assert not lane_change_available(FakeAlc(reason="model_lane_wait"), cs(), LCD.left)
  assert lane_change_available(FakeAlc(judged=False, reason="no_blindspot"), cs(), LCD.left)  # stock nudge without BSM


def test_real_lane_change_checks():
  for mode in (MODE_NUDGE, MODE_AUTO):
    d = Drive(mode=mode)
    d.seconds(3.0)
    assert lane_change_available(d.alc, d.cs, LCD.left), mode
    assert lane_change_available(d.alc, d.cs, LCD.right), mode
    d.cs.leftBlindspot = True
    d.seconds(0.1)
    assert not lane_change_available(d.alc, d.cs, LCD.left), mode
    assert lane_change_available(d.alc, d.cs, LCD.right), mode
    d.cs.leftBlindspot = False
    d.seconds(0.5)
    assert not lane_change_available(d.alc, d.cs, LCD.left), mode  # the blind spot must have been clear for a while
    d.seconds(2.0)
    # kova_bsmlcfix_1204 3 A (janpoo 2026-12-04 20:48): BLINDSPOT_CLEAR_TIME 3.0 s: 2.5 s after the warning it is not yet available
    assert not lane_change_available(d.alc, d.cs, LCD.left), mode
    d.left_lane = False  # no lane on the left
    d.seconds(1.0)
    assert not lane_change_available(d.alc, d.cs, LCD.left), mode
    assert lane_change_available(d.alc, d.cs, LCD.right), mode


def test_real_lane_change_mode_off():
  d = Drive(mode=MODE_OFF)
  d.seconds(3.0)
  assert not lane_change_available(d.alc, d.cs, LCD.left)
  assert not lane_change_available(d.alc, d.cs, LCD.right)


def test_real_lane_change_main_off():
  # janpoo 2026-12-01 00:43: no lane change with the cruise MAIN off, so the icons show none (white or gray in the cluster)
  for mode in (MODE_NUDGE, MODE_AUTO):
    d = Drive(mode=mode)
    d.seconds(3.0)
    assert lane_change_available(d.alc, d.cs, LCD.left), mode
    d.cs.cruiseState.available = False
    d.cc.enabled = False
    d.step()
    assert not lane_change_available(d.alc, d.cs, LCD.left), mode
    assert not lane_change_available(d.alc, d.cs, LCD.right), mode
    d.cs.cruiseState.available = True  # on again (ready, not engaged)
    d.step()
    assert lane_change_available(d.alc, d.cs, LCD.left), mode
    assert lane_change_available(d.alc, d.cs, LCD.right), mode


def test_main_off_is_not_a_lateral_reason():
  # the driver MAIN off makes cruise unavailable (wrongCarMode); the LFA button still turns always-on lateral on
  assert EventName.wrongCarMode in NOT_LATERAL_EVENTS
