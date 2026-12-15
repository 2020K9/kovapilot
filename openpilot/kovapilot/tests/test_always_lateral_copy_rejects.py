"""Always-on lateral and panda dropping stock-frame copies (11/29 drive, Ioniq 9, 7a4 and 7a5).

In 7.7 minutes always-on steering turned off 8 times with "TAKE CONTROL": each time 0.1 to 0.2 s after it took over
from cruise (brake), panda had rejected 5 to 11 of our frames in one pandaStates interval, and those were LFA 0x12A
hands-off copies that panda drops by design when their stock frame was already forwarded (at most 1 other rejected
frame in any of those intervals, measured on the comma). The copies are counted apart (carState.copyTxRejected), so only
our other frames count as panda refusing our steering, like sunnypilot MADS (controlsMismatchLateral) looks at
panda's lateral permission and not at frames panda drops for other reasons.

항시 조향과 판다가 일부러 버린 순정 프레임 사본: 사본 거절은 '판다가 조향을 막음'으로 세지 않는다.
"""
from openpilot.cereal import log
from openpilot.kovapilot.bridges.always_lateral_runtime import TX_BLOCKED_LIMIT
from openpilot.kovapilot.tests.test_always_lateral_runtime import Drive

EventName = log.OnroadEvent.EventName


def _interval(d, blocked, copies):
  d.cs.copyTxRejected += copies
  d.sm["pandaStates"][0].safetyTxBlocked += blocked
  d.sm.updated["pandaStates"] = True
  added = d.step()
  d.sm.updated["pandaStates"] = False
  return added + d.step(n=9)


def _taken_over():
  d = Drive()
  d.cruise_engage_then_cancel()
  _interval(d, 0, 0)  # first pandaStates sample after the takeover
  assert d.rt.engaged and d.rt.active
  return d


def test_drive_1129_copy_rejections_keep_steering():
  # the 8 measured intervals: 5 to 11 rejected frames, all but at most one of them copies
  for blocked, copies in ((5, 5), (6, 5), (9, 9), (11, 10), (15, 15), (18, 17)):
    d = _taken_over()
    assert _interval(d, blocked, copies) == []
    assert d.rt.engaged and d.rt.active


def test_copies_rejected_for_seconds_keep_steering():
  d = _taken_over()
  for _ in range(30):
    assert _interval(d, 10, 10) == []
  assert d.rt.engaged and d.rt.active


def test_panda_refusing_steering_still_turns_it_off_with_copies():
  d = _taken_over()
  assert _interval(d, 10 + TX_BLOCKED_LIMIT, 10) == []  # one interval can be the copy count read late (000007b0)
  assert _interval(d, 10 + TX_BLOCKED_LIMIT, 10) == [EventName.alwaysLateralUnavailable]
  assert not d.rt.engaged


def test_panda_refusing_steering_without_copies_turns_it_off():
  d = _taken_over()
  assert _interval(d, TX_BLOCKED_LIMIT, 0) == []
  assert _interval(d, TX_BLOCKED_LIMIT, 0) == [EventName.alwaysLateralUnavailable]


def test_below_the_limit_of_other_frames_keeps_it():
  d = _taken_over()
  for _ in range(5):
    assert _interval(d, 10 + TX_BLOCKED_LIMIT - 1, 10) == []
  assert d.rt.engaged


def test_drive_7b0_camera_mirror_copies_keep_steering():
  # 000007b0 343.1 s and 449.1 s: 9 and 17 blocked, 4 and 10 car-side copies, 5 and 7 camera MDPS mirror copies (0xEA),
  # which opendbc now counts in copyTxRejected too
  for blocked, copies in ((9, 4 + 5), (17, 10 + 7)):
    d = _taken_over()
    assert _interval(d, blocked, copies) == []
    assert _interval(d, 10, 10) == []
    assert d.rt.engaged and d.rt.active


def test_card_restart_resetting_the_copy_count_does_not_turn_it_off():
  d = _taken_over()
  _interval(d, 40, 40)
  d.cs.copyTxRejected = 0  # a new card process counts from 0 again
  assert _interval(d, 0, 0) == []
  assert d.rt.engaged
