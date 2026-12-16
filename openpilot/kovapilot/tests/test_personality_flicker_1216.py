"""KOVA kova_up10_1215 7부 (janpoo 12/16 18:44:28 글 1582694898291703839 '성향 깜빡임 고침 A' — 부모 18:22 글 1582689250342735905 의 A
'옮김 — 누르면 새 칸으로 바뀌고 되돌아가지 않습니다. 간격과 가속 값은 그대로입니다.'): 순정 #39566(3bf769c86) 성향 깜빡임 고침을 우리 칸에.
selfdrived params_thread 가 0.1 초마다 LongitudinalPersonality 를 읽어 self.personality 에 넣던 것을 파라미터 날 값이 바뀐 때만 넣음 —
간격 버튼을 누른 직후 params 스레드가 누르기 전 값을 읽어도 새 칸이 옛 칸으로 되돌아가지 않음. 넣는 값은 우리 칸 값(틀린 값 → 표준,
세 칸 차의 넷째 칸 → 표준). 그 밖(네 칸 차가 처음 4단을 알릴 때 · 테슬라 단 1~7 · 세 칸 차의 moreRelaxed 파라미터)은 고리마다 고치기 전
줄(0.1 초마다 다시 읽고 우리 칸으로 맞춤)과 같은 값. 진짜 params_thread 를 한 바퀴만 돌림(시험 안에서만 time.sleep 을 evt 를 세우는 가짜로).

The comma #39566 personality flicker fix on our gap levels: the params thread takes LongitudinalPersonality only when the raw param
changed, so a distance button press is not undone by a read of the value from before it; what it takes is our level (a wrong value
-> standard). Everything else gives the same personality, pass by pass, as the line before the fix.
"""
import pathlib

import pytest

from opendbc.car.structs import car
from opendbc.car.tesla.values import CAR as TESLA_CAR
from openpilot.cereal import log
from openpilot.kovapilot.config.longitudinal_personality import (
  FOUR_LEVEL_CAR_PARAM, CruiseGapLevels, clamp_personality, get_longitudinal_personality,
)
from openpilot.selfdrive.selfdrived import selfdrived
from openpilot.selfdrive.selfdrived.events import Events

P = log.LongitudinalPersonality
EN = log.OnroadEvent.EventName
PARAM = "LongitudinalPersonality"
CAR = "HYUNDAI_TEST_CAR"
TESLA = str(TESLA_CAR.TESLA_MODEL_Y_HW45)
OPENPILOT = pathlib.Path(__file__).parents[2]


class FakeParams:
  """the Params calls of params_thread and set_personality; stale[key] = what the next reads give (a read from before a write)"""

  def __init__(self, values=None):
    self.values = dict(values or {})
    self.puts = []
    self.stale: dict[str, list] = {}

  def get(self, key, return_default=False):
    if self.stale.get(key):
      return self.stale[key].pop(0)
    return self.values.get(key)

  def get_bool(self, key):
    return bool(self.get(key))

  def put(self, key, value, block=False):
    self.puts.append((key, value))
    self.values[key] = value


class OnePass:
  """the event params_thread loops on, set by the fake sleep at the end of its first pass"""

  def __init__(self):
    self.done = False

  def is_set(self):
    return self.done


def selfdrived_with(fingerprint=CAR, param=int(P.standard), remembered=False):
  """a SelfdriveD started as __init__ does it: the stock line, then _kova_init's gap levels and our level"""
  sd = object.__new__(selfdrived.SelfdriveD)
  sd.CP = car.CarParams.new_message(openpilotLongitudinalControl=True, carFingerprint=fingerprint)
  sd.params = FakeParams({PARAM: param, **({FOUR_LEVEL_CAR_PARAM: fingerprint} if remembered else {})})
  sd.personality = sd._personality_param = sd.params.get(PARAM, return_default=True)
  sd.gap_levels = CruiseGapLevels(sd.params, sd.CP.carFingerprint)
  sd.personality = clamp_personality(get_longitudinal_personality(sd.params), sd.gap_levels.levels)
  sd.events = Events()
  return sd


def thread_pass(sd, monkeypatch) -> int:
  """the real params_thread, one pass"""
  evt = OnePass()
  monkeypatch.setattr(selfdrived.time, "sleep", lambda s: setattr(evt, "done", True))
  sd.params_thread(evt)
  return int(sd.personality)


def before_fix_pass(sd) -> int:
  """the params_thread line before the fix (ace45ffbe): every pass, the param as our level"""
  sd.personality = clamp_personality(get_longitudinal_personality(sd.params), sd.gap_levels.levels)
  return int(sd.personality)


def frame(sd, gap, press=False):
  buttons = [{"type": "gapAdjustCruise", "pressed": False}] if press else []
  sd.events = Events()
  sd.update_personality(car.CarState.new_message(pcmCruiseGap=gap, buttonEvents=buttons))
  return int(sd.personality), EN.personalityChanged in sd.events.names


def test_the_start_is_as_the_fixture():
  # selfdrived_with starts as SelfdriveD.__init__ (the stock line) and _kova_init (our gap levels) do
  stock = (OPENPILOT / "selfdrive/selfdrived/selfdrived.py").read_text()
  addon = (OPENPILOT / "kovapilot/addon/selfdrived.py").read_text()
  assert stock.count('    self.personality = self._personality_param = self.params.get("LongitudinalPersonality", return_default=True)\n') == 1
  assert addon.count("    self.personality = clamp_personality(get_longitudinal_personality(self.params), self.gap_levels.levels)\n") == 1


@pytest.mark.parametrize("remembered", [False, True], ids=["three_levels", "four_levels"])
def test_a_press_is_not_undone_by_a_read_from_before_it(monkeypatch, remembered):
  sd = selfdrived_with(remembered=remembered)
  assert thread_pass(sd, monkeypatch) == int(P.standard)
  # the distance button: one closer (aggressive), the param written — the params thread read the param just before the write
  assert frame(sd, 0, press=True) == (int(P.aggressive), True)
  assert sd.params.values[PARAM] == int(P.aggressive)
  sd.params.stale[PARAM] = [int(P.standard)]
  assert thread_pass(sd, monkeypatch) == int(P.aggressive)  # before the fix: back to standard for a pass (the flicker)
  assert thread_pass(sd, monkeypatch) == int(P.aggressive)  # the next read has the new value
  # and again from there: aggressive -> the farthest level, a read of aggressive in between
  far = int(P.moreRelaxed) if remembered else int(P.relaxed)
  assert frame(sd, 0, press=True) == (far, True)
  sd.params.stale[PARAM] = [int(P.aggressive)]
  assert thread_pass(sd, monkeypatch) == far
  assert thread_pass(sd, monkeypatch) == far


def test_a_setting_comes_in_with_the_next_pass(monkeypatch):
  # a three level car: a value from the settings (comma, KovaLink, kovaweb) in the next pass, moreRelaxed as standard
  sd = selfdrived_with()
  rows = []
  for value in (P.relaxed, P.moreRelaxed, P.aggressive, P.standard, P.moreRelaxed, P.relaxed):
    sd.params.values[PARAM] = int(value)
    rows.append(thread_pass(sd, monkeypatch))
  assert rows == [int(P.relaxed), int(P.standard), int(P.aggressive), int(P.standard), int(P.standard), int(P.relaxed)]
  # a car remembered with four levels: moreRelaxed is its fourth
  sd = selfdrived_with(remembered=True)
  sd.params.values[PARAM] = int(P.moreRelaxed)
  assert thread_pass(sd, monkeypatch) == int(P.moreRelaxed)


@pytest.mark.parametrize("raw", [4, 7, -1, None])
def test_a_wrong_value_is_standard(monkeypatch, raw):
  sd = selfdrived_with(param=int(P.relaxed))
  assert sd.personality == int(P.relaxed)
  sd.params.values[PARAM] = raw
  assert thread_pass(sd, monkeypatch) == int(P.standard)
  assert selfdrived.LONGITUDINAL_PERSONALITY_MAP[sd.personality] == "standard"  # what update_alerts reads: no KeyError


# (car, remembered, start param, [(car gap level, distance button released)])
SCENES = [
  # a four level car not remembered yet: it reports 4 for the first time, follows the car one to one, button over four
  (CAR, False, int(P.relaxed), [(2, False), (3, False), (4, False), (4, False), (3, False), (2, True), (1, False), (4, False),
                                (0, False), (0, True), (0, True)]),
  (CAR, False, int(P.moreRelaxed), [(0, False), (3, False), (4, False), (2, False), (4, True), (0, False)]),
  # a Tesla: steps 1-7 over the three levels
  (TESLA, False, int(P.standard), [(0, False), (2, False), (2, False), (3, False), (4, False), (5, False), (6, False), (7, False),
                                   (6, False), (5, False), (4, False), (3, False), (2, False), (1, False), (1, True)]),
  # a three level car with a moreRelaxed param (from a four level car or the settings): standard, the button over three
  (CAR, False, int(P.moreRelaxed), [(0, False), (3, False), (2, True), (1, False), (2, True), (3, True), (0, False)]),
  (CAR, True, int(P.moreRelaxed), [(2, False), (3, False), (0, True), (4, False), (1, False)]),
]


def run_scene(scene, thread):
  fingerprint, remembered, param, steps = scene
  sd = selfdrived_with(fingerprint, param, remembered)
  rows = [("start", int(sd.personality), thread(sd))]
  for gap, press in steps:
    rows.append((frame(sd, gap, press), thread(sd), sd.gap_levels.levels))
  return rows, [list(p) for p in sd.params.puts]


@pytest.mark.parametrize("k", range(len(SCENES)))
def test_other_passes_as_before_the_fix(monkeypatch, k):
  after = run_scene(SCENES[k], lambda sd: thread_pass(sd, monkeypatch))
  before = run_scene(SCENES[k], before_fix_pass)
  assert after == before
  assert any(row[0][1] for row in after[0][1:])  # the scene changes the personality at least once
