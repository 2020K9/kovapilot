"""KOVA kova_up10_1215 6부 (janpoo 12/16 16:40:36 글 1582663726828494930 '1. B 2. B 3. A' — RESULT5 8절 ① B '성향 글 2.5초 동안 제한 숫자를
잠깐 숨김(감속은 그대로)'): 콤마 four 에서 순정 1.0 성향 글(#39554·#39567 — 설정 속도 자리, 바뀐 뒤 2.5초 + 섞임)이 그려지는 장마다 그 밑에
걸리는 우리 제한 숫자·까닭(그림자)·구간 줄은 안 그림, 성향 글이 안 그려지는 첫 장부터 다시 그림. 자리·잉크(시계 화면이 받는 상자)는 그대로,
계획기·감속 손 0(그리기만). 제한 없을 때·성향을 안 바꿀 때는 전과 같음(장마다 픽셀). 순정 파일 줄 0 — 순정 __init__ 의 LimitHud()·SectionHud()
두 줄이 addon(kovapilot/addon/mici_hud_renderer.py) 속성으로 성향 글 자리를 받음. 콤마 3/3X 는 1.0 에 성향 글이 없어 손 0.

On the comma four, drawn headless with the real widgets (test_limit_display_clock_1211's page), driving and clock pages: in every frame
the popup is drawn our limit display paints nothing and in every other frame it paints as before; the section line likewise where its
box is under the popup; the clock page gets the same boxes back; a fresh view with the check off (popup_ink None = 85e0b8cbd) draws
the same pixels in every frame without a limit, without a change, and in every frame without the popup.
"""
import inspect
from types import SimpleNamespace

import numpy as np
import pytest

from openpilot.kovapilot.display.limit_hud import overlaps
from openpilot.kovapilot.display.screen_mode import SCREEN_MODE_CLOCK, SCREEN_MODE_DRIVING
from openpilot.kovapilot.longitudinal import limit_display as ld
from openpilot.kovapilot.tests import test_limit_display_clock_1211 as tl
from openpilot.kovapilot.tests.test_clock_view import app, sm  # noqa: F401 (the fixtures)
from openpilot.kovapilot.tests.test_limit_display_clock_1211 import page  # noqa: F401 (the fixture)
from openpilot.kovapilot.tests.test_section_fix_1214 import OK, Navigation, headless
from openpilot.selfdrive.ui.mici.onroad import hud_renderer as mici_hud
from openpilot.selfdrive.ui.ui_state import ui_state

POPUP = "driving personality"  # the popup's second line (tr: the comma four has no translation for it)
MODES = pytest.mark.parametrize("mode", [SCREEN_MODE_DRIVING, SCREEN_MODE_CLOCK], ids=["driving", "clock"])
START = 1000.0  # the page's fake clock at its start


@pytest.fixture
def level(monkeypatch):
  """the personality selfdriveState carries in every frame of the page (its Feed puts the message through tl._put)"""
  value = SimpleNamespace(now=1)
  real = tl._put

  def put(msgs, name, msg):
    if name == "selfdriveState":
      msg.selfdriveState.personality = value.now
    real(msgs, name, msg)
  monkeypatch.setattr(tl, "_put", put)
  return value


class Spy:
  """per frame of one view: popup drawn (its 'driving personality' line), limit / section painted (their _draw / _stack with paint)"""
  def __init__(self, monkeypatch, view):
    self.texts, self.painted = [], {"limit": 0, "section": 0}
    real_text = mici_hud._draw_text
    monkeypatch.setattr(mici_hud, "_draw_text", lambda font, text, *a: self.texts.append(text) or real_text(font, text, *a))
    hud = view._hud_renderer
    # paint is the 7th positional argument of LimitHud._draw and SectionHud._draw, the 8th of SectionHud._stack (absent: True)
    for target, name, key, at in ((hud._kova_limit, "_draw", "limit", 6), (hud._kova_section, "_stack", "section", 7),
                                  (hud._kova_section, "_draw", "section", 6)):
      real = getattr(target, name)

      def spied(*args, real=real, key=key, at=at):
        box = real(*args)
        if (len(args) <= at or args[at]) and box is not None:
          self.painted[key] += 1
        return box
      monkeypatch.setattr(target, name, spied)

  def frame(self, page, view):  # noqa: F811
    self.texts.clear()
    self.painted.update(limit=0, section=0)
    screen = page.frame(view)
    return SimpleNamespace(screen=screen, popup=POPUP in self.texts, limit=self.painted["limit"] > 0, section=self.painted["section"] > 0)


def run(page, level, monkeypatch, *, change, limit=(30, ld.CAMERA), zone=None, check=True, after=80):  # noqa: F811
  """a fresh view from the page's start time: 60 frames at standard (the set speed shown after engaging is gone), then `after` frames at
  level `change` (None: no change); check False: the popup check off (popup_ink None, as 85e0b8cbd). The frames after the change."""
  page.now[0] = START
  level.now = 1
  page.feed.limit = limit
  view = page.new_view()
  hud = view._hud_renderer
  if zone is not None:
    hud._kova_section.sm = Navigation()
    hud._kova_section.sm.record = zone
  if not check:
    hud._kova_limit.popup_ink = hud._kova_section.popup_ink = None
  spy = Spy(monkeypatch, view)
  for _ in range(60):
    spy.frame(page, view)
  if change is not None:
    level.now = change
  rows = [spy.frame(page, view) for _ in range(after)]
  view.close()
  return rows


@headless
@MODES
@pytest.mark.parametrize("change", [0, 2, 3], ids=["aggressive", "relaxed", "more_relaxed"])
def test_the_limit_waits_while_the_popup_is_drawn(page, level, monkeypatch, mode, change):  # noqa: F811
  monkeypatch.setattr(ui_state, "screen_mode", mode)
  rows = run(page, level, monkeypatch, change=change)
  popup = [i for i, row in enumerate(rows) if row.popup]
  # 2.5 s after the change (49 frames of 50 ms) and its 0.1 s fade-out to 1e-2 (12 frames at 20 fps), drawn from the 2nd frame on
  assert popup == list(range(1, 1 + len(popup))) and 55 <= len(popup) <= 65
  assert all(row.limit == (not row.popup) for row in rows)  # not in a frame with the popup, in every frame without it
  assert rows[-1].limit and not rows[-1].popup


@headless
@MODES
def test_the_section_line_waits_only_where_the_popup_is_over_it(page, level, monkeypatch, mode):  # noqa: F811
  monkeypatch.setattr(ui_state, "screen_mode", mode)
  for change, under in ((0, True), (3, True), (2, False)):  # 'aggressive' and 'more relaxed' reach the line, 'relaxed' ends before it
    rows = run(page, level, monkeypatch, change=change, zone=OK)
    assert all(row.limit == (not row.popup) for row in rows)
    assert all(row.section == (not (row.popup and under)) for row in rows), change


@headless
@MODES
@pytest.mark.parametrize("case", ["no_limit", "no_change"])
def test_without_a_limit_or_a_change_every_frame_as_before(page, level, monkeypatch, mode, case):  # noqa: F811
  # no limit (and no section line): nothing of ours where the popup is — a change; a limit and a section line — no change
  monkeypatch.setattr(ui_state, "screen_mode", mode)
  kwargs = {"limit": (0, ld.NONE), "change": 2} if case == "no_limit" else {"change": None, "zone": OK}
  new, old = run(page, level, monkeypatch, **kwargs), run(page, level, monkeypatch, check=False, **kwargs)
  assert any(row.popup for row in new) == (case == "no_limit") and all(row.limit == (case == "no_change") for row in new)
  assert all(np.array_equal(a.screen, b.screen) for a, b in zip(new, old, strict=True))


@headless
@MODES
def test_frames_without_the_popup_as_before_and_the_same_boxes_back(page, level, monkeypatch, mode):  # noqa: F811
  monkeypatch.setattr(ui_state, "screen_mode", mode)
  got = {True: [], False: []}
  real = mici_hud.HudRenderer.render_clock_top

  def spied(self, rect):
    boxes = real(self, rect)
    got[self._kova_limit.popup_ink is not None].append([(b.x, b.y, b.width, b.height) for b in boxes])
    return boxes
  monkeypatch.setattr(mici_hud.HudRenderer, "render_clock_top", spied)
  new, old = run(page, level, monkeypatch, change=3, zone=OK), run(page, level, monkeypatch, change=3, zone=OK, check=False)
  assert sum(row.popup for row in new) > 50
  assert all(np.array_equal(a.screen, b.screen) == (not a.popup) for a, b in zip(new, old, strict=True))
  assert got[True] == got[False]  # the clock page lays out the clock and route guidance as before (nothing on the driving page)
  assert (len(got[True]) > 0) == (mode == SCREEN_MODE_CLOCK)


def test_the_stock_file_has_no_line_for_it():
  # the popup as _kova_popup_ink reads it, and our hook and widgets as in 5부 (no stock line added)
  draw = inspect.getsource(mici_hud.HudRenderer._draw_set_speed)
  assert "personality_alpha = self._personality_alpha_filter.update(" in draw and "if personality_alpha > 1e-2:" in draw
  assert ("_draw_text(self._font_bold, tr(self._personality), rl.Vector2(rect.x + 17, rect.y + 6), FONT_SIZES.personality, " +
          "personality_alpha, rect)") in draw
  assert ('_draw_text(self._font_semi_bold, tr("driving personality"), rl.Vector2(rect.x + 17, rect.y + 88), FONT_SIZES.max_speed, ' +
          'personality_alpha, rect)') in draw
  render = inspect.getsource(mici_hud.HudRenderer._render)
  assert "if self.is_cruise_set:\n      self._draw_set_speed(rect)" in render
  assert ("if self._can_draw_top_icons:\n      self._kova_limit.draw_mici(rect, ui_state)" in render and
          "self._kova_section.draw_mici(rect, ui_state, self._kova_limit)" in render)
  init = inspect.getsource(mici_hud.HudRenderer.__init__)
  assert "self._kova_limit = LimitHud()" in init and "self._kova_section = SectionHud()" in init
  stock = inspect.getsource(mici_hud)
  assert "popup_ink" not in stock and "_kova_popup" not in stock


@headless
def test_the_comma_four_widgets_get_the_popup_the_comma_3x_ones_not(app):  # noqa: F811
  from openpilot.selfdrive.ui.onroad import hud_renderer as big
  four, three = mici_hud.HudRenderer(), big.HudRenderer()
  assert four._kova_limit.popup_ink == four._kova_popup_ink and four._kova_section.popup_ink == four._kova_popup_ink
  assert three._kova_limit.popup_ink is None and three._kova_section.popup_ink is None
  assert "personality" not in inspect.getsource(big)  # comma 1.0 has no personality popup on the comma 3/3X


def test_overlaps_needs_a_shared_area():
  box = SimpleNamespace(x=10, y=10, width=10, height=10)
  assert overlaps(box, SimpleNamespace(x=19, y=19, width=5, height=5))
  assert not overlaps(box, SimpleNamespace(x=20, y=10, width=5, height=5)) and not overlaps(box, SimpleNamespace(x=10, y=20, width=5, height=5))
