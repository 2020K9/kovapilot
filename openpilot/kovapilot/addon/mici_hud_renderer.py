"""KOVA addon for selfdrive/ui/mici/onroad/hud_renderer.py: the clock page's top left of the comma four HUD, as a mixin of the stock
HudRenderer (kova_up10_1215 5부, RESULT4 2절 '다음 차례' — 화면 hook).

The stock file keeps `class HudRenderer(MiciHudAddon, Widget)`, LimitHud/SectionHud made in __init__, the limit display and the
section line at the end of its _render (three lines marked # KOVA), the set speed shown with the limit display in _draw_set_speed and
our wheel rule (janpoo 12/16 12:41:53 '2. 핸들과 초록간격은 우리 규칙 그대로' — in place, drawn instead of comma's). Same code as when
render_clock_top was inside hud_renderer.py.
KOVA: 콤마 four HUD 의 시계 화면 왼쪽 위 그리기(믹스인) — 순정 hud_renderer.py 는 _render 끝 세 줄 + 핸들·설정 속도 줄.
"""
import raylib_nb as rl

from openpilot.kovapilot.display.limit_hud import ink
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.lib.multilang import tr
from openpilot.system.ui.lib.text_measure import measure_text_cached


class MiciHudAddon:
  # KOVA kova_limithudfix_1211 (janpoo 12/11 12:33:49 '... 원래 위치에 보여도 괜찮어', 12:34:29 '굳이 새로 만들지 않고 같이 속도 표시
  # 코드를 같이 써도 된다는 뜻이야'): the clock page calls this page's own top left drawing as _render does — _update_state,
  # _draw_set_speed and the limit display (same place, size and times). Returns their ink: the clock hides under it, route guidance
  # goes below it. KOVA: 시계 화면이 운전 화면 왼쪽 위 그리기를 그대로 부름(같은 자리·크기·때) — 그린 글자 자리(잉크)를 줌.
  def render_clock_top(self, rect: rl.Rectangle) -> list[rl.Rectangle]:
    from openpilot.selfdrive.ui.mici.onroad.hud_renderer import FONT_SIZES, KM_TO_MILE  # the stock file, which imports this one
    self._update_state()
    boxes = []
    if self.is_cruise_set:
      self._draw_set_speed(rect)
      if self._set_speed_alpha >= 1e-2:  # the number and MAX where _draw_set_speed puts them
        text = str(round(self.set_speed * (1.0 if ui_state.is_metric else KM_TO_MILE)))
        boxes = [ink(rect.x + 17, rect.y - 4, measure_text_cached(self._font_display, text, FONT_SIZES.set_speed).x, FONT_SIZES.set_speed),
                 ink(rect.x + 25, rect.y + 109, measure_text_cached(self._font_semi_bold, tr("MAX"), FONT_SIZES.max_speed).x, FONT_SIZES.max_speed)]
    # KOVA kova_sectionfix_1214 (janpoo 12/14 00:05:17 'c.A', 00:19:27 'd.A'): the section line too, where _render draws it, its box with
    # theirs. KOVA: 시계 화면에도 구간 한 줄(운전 화면과 같은 자리) — 그 상자도 줌(겹칠 때만 시계 숨김·길 안내는 그 밑·알림 동안 0).
    # kova_sectionfix_1214_p2 (janpoo 12/14 05:27:32 'f. 그냥 목표속도 제한 속도가 보일 때 같이 보여주면되'): only in a frame that draws the
    # set speed number or the limit display, kovaNavigation read every frame. KOVA: 설정 속도 숫자·제한 표시가 그려지는 장에만(ⓕ, 받기는 장마다).
    if not self._can_draw_top_icons:
      return boxes
    boxes += self._kova_limit.draw_mici(rect, ui_state)
    return boxes + self._kova_section.draw_mici(rect, ui_state, self._kova_limit, bool(boxes))
