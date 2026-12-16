"""KOVA kova_up10_1215 5부 (janpoo 12/16 12:41:53 글 1582603651656978444 '2. … 다른 부분에 추가되거나 개선된게 있으면 반영해줘'): 순정 1.0
#39466(81d479c4d 'mici: keep long indicator through ignition') 따름 — 우리 간격 그림(4칸 사다리꼴·크루즈 초록, 우리 규칙 그대로)이 시동 직후
selfdriveState 를 받기 전에도 사라지지 않고 저장된 칸(personality_param·personality_levels_param)으로 그려짐(오프로드처럼). 저장된 칸이 받은
칸으로 바뀔 때는 바뀐 칸 빛(2.5초)을 안 냄(전에 그때 안 그렸을 때처럼), 받은 뒤 바꾸면 빛은 그대로.

Our distance indicator keeps showing through ignition as comma 1.0's does: before this drive's selfdriveState, the remembered level;
no 2.5 s highlight where the remembered level gives way to the received one, the highlight as before for a change after that.
Through the real UIState status, StatusFade and LongIndicator._render (test_gap_bar_green_1210.Drive).
"""
import pytest

from openpilot.kovapilot.tests.test_gap_bar_green_1210 import DISENGAGED, ENGAGED, Drive, split


def glow(frames):
  """the highest glow picture alpha of these frames (the 2.5 s highlight of a changed level)"""
  return max((c.a for f in frames for c in split(f)[1]), default=0.0)


@pytest.mark.parametrize("levels", [3, 4])
@pytest.mark.parametrize("state", [DISENGAGED, ENGAGED], ids=["disengaged", "engaged"])
def test_before_selfdrive_state_the_remembered_level(levels, state):
  d = Drive(levels=levels, personality=0, received=False)
  d.ui.personality_param = levels - 1  # the message not received yet says 0
  bars, _, car = split(d.settle(state))
  assert len(bars) == levels and set(car) == {"car", "car_green"}
  assert d.settle(state) == Drive(levels=levels, personality=levels - 1).settle(state)


def test_no_highlight_when_the_remembered_level_gives_way():
  d = Drive(levels=3, personality=0, received=False)
  d.ui.personality_param = 0
  d.frames(50, DISENGAGED)
  d.received = True
  assert glow(d.frames(20, DISENGAGED, personality=2)) == pytest.approx(0.0, abs=1e-6)


def test_highlight_after_it_as_before():
  d = Drive(levels=3, personality=0)
  d.frames(50, ENGAGED)
  assert glow(d.frames(20, ENGAGED, personality=2)) > 0.5
