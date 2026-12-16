"""KOVA kova_up10_1215 5부 (janpoo 12/16 12:41:53 글 1582603651656978444 '2. 핸들과 초록간격은 우리 규칙 그대로 쓰고 다른 부분에
추가되거나 개선된게 있으면 반영해줘'): the comma 1.0 driving personality popup (mici onroad/hud_renderer.py, #39554/#39567) writes
str(selfdriveState.personality) through tr — our fourth level (moreRelaxed, a car whose own cruise gap has four levels) would read
'moreRelaxed'. It gets the name the comma four settings give it (mici layouts/settings/driving.py PERSONALITY_OPTIONS[3]
'more relaxed'); the three comma levels keep comma 1.0's text. The comma 3/3X has no such popup in comma 1.0 (its settings call the
fourth 'Relaxed+', ko '더 편안한' — layouts/settings/toggles.py PERSONALITY_BUTTONS).
KOVA: 순정 1.0 성향 글(#39567)의 넷째 칸(moreRelaxed)만 우리 콤마 four 설정 화면 이름 'more relaxed' 로 — 1~3칸은 1.0 그대로.
콤마 3/3X 는 1.0 에 성향 글이 없음(설정 이름은 'Relaxed+'·'더 편안한').
"""

MORE_RELAXED = "moreRelaxed"  # str(log.LongitudinalPersonality.moreRelaxed) in a message
MORE_RELAXED_NAME = "more relaxed"  # the comma four settings' name (mici driving.PERSONALITY_OPTIONS[3])


def personality_text(personality: str) -> str:
  """The popup's text before tr: the settings name for our fourth level, comma 1.0's str(personality) for the others."""
  return MORE_RELAXED_NAME if personality == MORE_RELAXED else personality
