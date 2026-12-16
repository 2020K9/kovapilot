"""KOVA addon for selfdrive/controls/lib/desire_helper.py: our automatic lane change (AutoLaneChange, kovapilot/lateral/auto_lane_change.py,
steering.lane_change_mode) at its places in the stock lane change state machine, as a mixin of the stock DesireHelper (janpoo 12/16
13:11:22 '2. C' — 자리마다 hook).

The stock DesireHelper.update keeps its own lines (comma 1.0's, #39549 included) and calls these at each place, marked # KOVA: the speed
floor (_kova_speed_min), off (_kova_disabled), stopped (_kova_stopped), the turn signal counted as coming on again when engaging
(_kova_blinker_came_on), the side lane checks next to the blind spot (_kova_side_occupied), the nudge (_kova_nudge_allowed,
_kova_nudge_started), the automatic start (_kova_start_allowed and alc.started), the cancels while starting (_kova_canceled: back to the
original lane, or the Tesla steering pause), the end (_kova_finished). alc None: every call answers as the stock code without it. The
calls into AutoLaneChange are the ones the inline KOVA lines made, in the same order and frames (desire replay p5/s/dh_replay.py).
One stock line is replaced, not called: with the turn signal still on at the end of a lane change the stock code goes back to
preLaneChange; ours goes off (ONE_LANE_PER_SIGNAL).
KOVA: 우리 자동 차선 변경을 순정 상태 기계 자리마다 부르는 줄로(믹스인) — alc None 이면 순정 그대로, AutoLaneChange 부름은 전과 같은 차례.
"""

# KOVA: one lane per turn signal (janpoo 2026-11-30 21:13 1A). With the signal still on the car keeps the new lane; prev_one_blinker
# stays set while it is on, so the next lane change needs the signal off and on again (stock openpilot went back to preLaneChange and a
# held stalk changed lanes again). KOVA: 깜빡이 한 번에 한 차로(순정은 preLaneChange 로 돌아가 다시 바꿈).
ONE_LANE_PER_SIGNAL = True


class DesireHelperAddon:
  @staticmethod
  def _kova_speed_min(alc, stock: float) -> float:
    """KOVA steering.lane_change_mode: the lane change speed floor of the setting (the stock one without alc)."""
    return stock if alc is None else alc.speed_min(stock)

  @staticmethod
  def _kova_disabled(alc) -> bool:
    """KOVA 0 (off): no lane change, the car keeps its lane."""
    return alc is not None and alc.lane_change_disabled()

  @staticmethod
  def _kova_stopped(alc) -> None:
    if alc is not None:
      alc.stopped()

  def _kova_blinker_came_on(self, alc) -> bool:
    """KOVA kova_blinkerresume_1204 (janpoo 2026-12-04 20:47): engaging with the turn signal on is that signal coming on
    (AutoLaneChange.blinker_renewed: carControl.enabled false -> true with one signal on, judged lane change cars, not once the
    signal has crossed into the next lane); the speed floor and the rest are unchanged."""
    return not self.prev_one_blinker or (alc is not None and alc.blinker_renewed())

  def _kova_side_occupied(self, alc) -> bool:
    """KOVA: a side-lane radar object blocks like the blind spot (cars whose radar is used; nothing without radar), and the stock rear
    cell (CAN-FD CCNC_0x162, stock HDA on) the same way; nothing without trusted cells. Both asked every frame, radar first."""
    if alc is None:
      return False
    radar = alc.radar_occupied(self.lane_change_direction)
    rear = alc.rear_cell_occupied(self.lane_change_direction)
    return bool(radar or rear)

  def _kova_nudge_allowed(self, alc) -> bool:
    """KOVA 1 and 2: the nudge needs the same side-lane check as the automatic start."""
    return alc is None or alc.nudge_allowed(self.lane_change_direction)

  def _kova_nudge_started(self, alc) -> None:
    if alc is not None:
      alc.nudge_started(self.lane_change_direction)  # the driver lane change, not watched after it starts

  def _kova_start_allowed(self, alc) -> bool:
    """KOVA: the automatic lane change start (AutoLaneChange.start_allowed)."""
    return alc is not None and alc.start_allowed(self.lane_change_direction)

  def _kova_canceled(self, alc) -> bool:
    """While starting: a canceled automatic lane change before crossing (AutoLaneChange steers back to the original lane), or the
    Tesla steering pause cancel. True: the stock caller turns the lane change off."""
    if alc is None:
      return False
    if alc.abort_reason(self.lane_change_direction):
      # canceled automatic lane change before crossing: AutoLaneChange steers back to the original lane
      alc.begin_return()
      return True
    # KOVA kova_teslasoftovimpl_1211 (janpoo 12/11 18:44:20): the driver steers against the lane change while openpilot steering
    # pauses for the driver (Tesla, AutoLaneChange.steer_pause_cancel): off as the old disengage did (stopped(), no return to
    # the original lane on that car); that turn signal starts no new one until it goes off and on (prev_one_blinker)
    # KOVA: 쉼 중 반대쪽 힘 = 예전 해제처럼 차선 변경 끝(되돌아가기 없음, 깜빡이 껐다 켜야 다시) · 다른 차는 늘 거짓
    # KOVA kova_teslasoftovimpl_1211 4차 (janpoo 12/11 20:09:26 'A'): and openpilot does not take the wheel back until the model
    # ends that lane change (AutoLaneChange.end_with_steer_hold: stopped() and the hold; latActive stays true)
    # KOVA 4차: 끝낸 뒤 모델이 끝낼 때까지(길어도 시작 뒤 10초) 다시 안 잡음(붙듦)
    if alc.steer_pause_cancel(self.lane_change_direction):
      alc.end_with_steer_hold(self.lane_change_timer)
      return True
    return False

  @staticmethod
  def _kova_finished(alc) -> None:
    if alc is not None:
      alc.finished()
