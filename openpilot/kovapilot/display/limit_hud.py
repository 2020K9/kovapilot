"""KOVA kova_limithudimpl_1211 (janpoo 12/11 08:15:59 '4.제한 기간 동안 화면에 B로 표시되고 화면에 계속 보이길 바랍니다. 현대 기아도
마찬가지입니다.', 09:13:08 '3. A' the comma screen only): draws longitudinalPlan.kovaLimitTargetKph and kovaLimitReason
(kovapilot/longitudinal/limit_display.py) next to the set speed, the set speed itself as before:
- comma 3/3X (selfdrive/ui/onroad/hud_renderer.py): a box like the set speed box on its right;
- comma four (selfdrive/ui/mici/onroad/hud_renderer.py): right of the set speed number (shown while this shows too, kova_limithudfix_1211),
  under it when the screen is too narrow (navigation panel); not under an alert.
  kova_limithudfix_1211 (janpoo 12/11 12:24:48 '검은 배경없이 보여주는게 깔끔하지 않을까?'): no box, the set speed's drop shadow
  behind the number and the reason; the clock page calls the same drawing (12:33:49, 12:34:29) and needs its ink.
The number in the set speed's unit; the reason in English with the UI fonts, as the other KOVA comma screen text (the clock's MON):
the UI's Korean font has only the letters of its translations (no '턱' of 방지턱, no '커' of 커브), so Korean words would miss letters.
KOVA: 콤마 화면 설정 속도 옆에 목표 숫자·까닭(설정 숫자 손 0) — 까닭은 영어(화면 한글 글꼴에 '턱'·'커' 가 없음).
kova_limithudfix_1211: 콤마 four 는 검은 상자 없이 설정 속도와 같은 그림자 · 시계 화면도 같은 그리기를 부르고 글자 자리(잉크)를 씀.
"""
import raylib_nb as rl

from openpilot.kovapilot.longitudinal.limit_display import BUMP, CAMERA, CURVE, NAV_TURN, ROAD_LIMIT, SECTION
from openpilot.system.ui.lib.application import FONT_SCALE, FontWeight, gui_app
from openpilot.system.ui.lib.text_measure import measure_text_cached

# KOVA: 카메라·구간·방지턱·도로 제한·커브·회전
REASONS = {CAMERA: "CAMERA", SECTION: "SECTION", BUMP: "BUMP", ROAD_LIMIT: "LIMIT", CURVE: "CURVE", NAV_TURN: "TURN"}
NUMBER_COLOR, REASON_COLOR, BOX_COLOR = rl.Color(255, 200, 0, 255), rl.Color(255, 255, 255, 230), rl.Color(0, 0, 0, 166)
# KOVA kova_limithudfix_1211: Inter's digits and capitals in raylib's line box (hhea ascender 2728, descender -680, OS/2 cap
# height 2048, as clock_route_view BASELINE and CAP_HEIGHT): their top 0.2 of the box down, 0.6 of it tall.
# KOVA: Inter 숫자·대문자 잉크 = 글줄 상자 위에서 0.2 아래부터 0.6 높이.
CAPS_TOP, CAPS_HEIGHT = (2728 - 2048) / 3408, 2048 / 3408


def ink(x: float, y: float, width: float, size: float) -> rl.Rectangle:
  """KOVA kova_limithudfix_1211: where digits and capitals drawn at (x, y) in size (before FONT_SCALE) put their ink."""
  return rl.Rectangle(x, y + CAPS_TOP * size * FONT_SCALE, width, CAPS_HEIGHT * size * FONT_SCALE)


def overlaps(a: rl.Rectangle, b: rl.Rectangle) -> bool:
  """KOVA kova_up10_1215 6부: two boxes share an area (touching edges do not)."""
  return a.x < b.x + b.width and b.x < a.x + a.width and a.y < b.y + b.height and b.y < a.y + a.height


class LimitHud:
  # KOVA kova_up10_1215 6부 (janpoo 12/16 16:40:36 글 1582663726828494930 '1. B'): set by the comma four HUD (addon/mici_hud_renderer.py) —
  # popup_ink(rect) gives the boxes of its personality popup drawn in rect in this frame ([] when none); while one is over our ink
  # draw_mici draws nothing and returns the same ink (the clock page keeps its layout). None: always drawn as before.
  # KOVA: 콤마 four HUD 가 넣음 — 성향 글이 우리 잠크 위에 있으면 안 그림(자리는 그대로 돌려줌).
  popup_ink = None

  def shown(self, ui_state) -> tuple[str, int] | None:
    """(number in the screen's unit, reason) of the last longitudinalPlan while onroad, else None."""
    # KOVA kova_up10_1215 5부 B: our two fields are in kovaLongitudinalPlan (sent just before longitudinalPlan)
    plan = ui_state.sm['kovaLongitudinalPlan'] if ui_state.started and ui_state.received_since_started('kovaLongitudinalPlan') else None
    if plan is None or plan.kovaLimitReason not in REASONS or not 0 < plan.kovaLimitTargetKph < 255:
      return None
    return str(round(plan.kovaLimitTargetKph * (1.0 if ui_state.is_metric else 0.621371))), plan.kovaLimitReason

  def _draw(self, x: float, y: float, width: float, number: str, reason: int, sizes: tuple[int, int, int, int],
            paint: bool = True) -> list[rl.Rectangle]:
    """The number and the reason centered in width from x; sizes: number size, reason size, their y offsets. Returns their ink.
    paint False: their ink only, nothing drawn (kova_up10_1215 6부)."""
    boxes = []
    for text, weight, size, top, color in ((number, FontWeight.BOLD, sizes[0], sizes[2], NUMBER_COLOR),
                                           (REASONS[reason], FontWeight.SEMI_BOLD, sizes[1], sizes[3], REASON_COLOR)):
      font = gui_app.font(weight)
      left = x + (width - (text_width := measure_text_cached(font, text, size).x)) / 2
      if paint:
        rl.draw_text_ex(font, text, rl.Vector2(left, y + top), size, 0, color)
      boxes.append(ink(left, y + top, text_width, size))
    return boxes

  def draw_big(self, rect: rl.Rectangle, ui_state) -> None:
    """comma 3/3X: a 220 x 204 box 24 px right of the set speed box (hud_renderer._draw_set_speed: x 60, y 45, 200 or 172 wide)."""
    if (shown := self.shown(ui_state)) is not None:
      set_width = 200 if ui_state.is_metric else 172
      box = rl.Rectangle(rect.x + 60 + (172 - set_width) // 2 + set_width + 24, rect.y + 45, 220, 204)
      rl.draw_rectangle_rounded(box, 0.35, 10, BOX_COLOR)
      rl.draw_rectangle_rounded_lines_ex(box, 0.35, 10, 6, NUMBER_COLOR)
      self._draw(box.x, box.y, box.width, *shown, (90, 40, 77, 27))

  def draw_mici(self, rect: rl.Rectangle, ui_state) -> list[rl.Rectangle]:
    """comma four: in 136 x 112 right of the set speed number (mici hud_renderer._draw_set_speed: x 17, Inter Bold 112), under it
    when that does not fit; no box, the set speed's drop shadow (its 162 px circle) behind (kova_limithudfix_1211). Returns the ink.
    kova_up10_1215 6부: nothing drawn (the same ink returned) while the personality popup (popup_ink) is over it."""
    if (shown := self.shown(ui_state)) is not None:
      set_kph = ui_state.sm['carState'].vCruiseCluster
      set_text = str(round(set_kph * (1.0 if ui_state.is_metric else 0.621371))) if 0 < set_kph < 255 else "–"
      x, y = rect.x + 17 + measure_text_cached(gui_app.font(FontWeight.DISPLAY), set_text, 112).x + 8, rect.y + 6
      if x + 136 > rect.x + rect.width:
        x, y = rect.x + 9, rect.y + 156
      # KOVA kova_up10_1215 6부 (janpoo 12/16 16:40:36 '1. B'): the number, the reason and their shadow wait while the popup is over them.
      # KOVA: 성향 글이 겹치는 동안 숫자·까닭·그림자 안 그림(자리는 그대로 돌려줌).
      popup = self.popup_ink(rect) if self.popup_ink is not None else []
      if popup:
        boxes = self._draw(x, y, 136, *shown, (64, 30, 0, 72), False)
        if any(overlaps(line, box) for line in popup for box in boxes):
          return boxes
      rl.draw_circle_gradient(rl.Vector2(x + 68, y + 56), 162 // 2, rl.Color(0, 0, 0, int(255 / 2)), rl.BLANK)
      return self._draw(x, y, 136, *shown, (64, 30, 0, 72))
    return []
