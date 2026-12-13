"""KOVA kova_sectionavgimpl_1213 (janpoo 12/13 10:05:12 '7.B' the comma screen and KovaLink): one line while in a section zone, from
kovaNavigation.sectionAverage (kovapilot/navigation/section_average.py), by the rule of the KovaLink app (CONTRACT): unknown fields
left out, "CAN'T MEET" in the target's place, no target without a seen start, the limit only without an average; the target dim while
the car does not follow it (stage 1: always, the car keeps the limit cap).
- comma 3/3X (selfdrive/ui/onroad/hud_renderer.py): under the set speed box;
- comma four (selfdrive/ui/mici/onroad/hud_renderer.py): under the set speed (under the limit display when that went under it).
English like the limit display (limit_hud.py): the UI fonts have no 평·균·남·목·못·맞·춤 (selfdrive/ui/translations), and no '·'.
The UI's SubMaster has no kovaNavigation, so this keeps its own (selfdrive/ui/ui_state.py untouched).
KOVA: 구간 안일 때 한 줄(평균·남은 거리·목표, 목표는 흐리게 = 보기만) — 영어(화면 글꼴에 '평·균·남·목·못·맞·춤' 없음), 받개는 이 파일 안.
"""
import raylib_nb as rl

from openpilot.system.ui.lib.application import FontWeight, gui_app
from openpilot.system.ui.lib.text_measure import measure_text_cached

SERVICE = "kovaNavigation"
TEXT_COLOR, DIM_COLOR, BOX_COLOR = rl.Color(255, 255, 255, 235), rl.Color(255, 255, 255, 110), rl.Color(0, 0, 0, 150)


def section_pieces(section, short: bool = False) -> list[tuple[str, bool]]:
  """(text, dim) pieces of the line from a kovaNavigation.sectionAverage, [] outside a zone; short: 'AVG' for 'SECTION AVG'."""
  try:
    state = str(section.state)
    if not section.active or state == "none":
      return []
    if state == "unknown":
      return [(f"SECTION {section.limitKph}", False)]
    head = f"{'AVG' if short else 'SECTION AVG'} {section.averageKph:.0f}" if section.averageKph >= 0 else f"SECTION {section.limitKph}"
    pieces = [(head, False)]
    if section.remainingM >= 0:
      pieces.append((f" • {section.remainingM / 1000:.1f} km", False))
    if state == "cannotMeet":
      pieces.append((" • CAN'T MEET", not section.applied))
    elif state == "ok" and section.targetKph > 0:
      pieces.append((f" • TARGET {section.targetKph}", not section.applied))
    return pieces
  except (AttributeError, TypeError, ValueError):
    return []


class SectionHud:
  def __init__(self):
    self.sm = None  # its own SubMaster, made at the first draw

  def section(self, ui_state):
    """The last fresh kovaNavigation.sectionAverage while onroad, else None."""
    if not ui_state.started:
      return None
    try:
      if self.sm is None:
        import openpilot.cereal.messaging as messaging
        self.sm = messaging.SubMaster([SERVICE])
      self.sm.update(0)
      return self.sm[SERVICE].sectionAverage if self.sm.alive[SERVICE] and self.sm.valid[SERVICE] else None
    except Exception:
      return None

  def _draw(self, x: float, y: float, size: float, max_width: float, pieces: list[tuple[str, bool]]) -> None:
    font = gui_app.font(FontWeight.SEMI_BOLD)
    width = sum(measure_text_cached(font, text, int(size)).x for text, _ in pieces)
    if width > max_width:  # smaller rather than cut
      size *= max_width / width
    size = int(size)
    widths = [measure_text_cached(font, text, size).x for text, _ in pieces]
    height = measure_text_cached(font, pieces[0][0], size).y
    pad = size * 0.3
    rl.draw_rectangle_rounded(rl.Rectangle(x, y, sum(widths) + 2 * pad, height + pad), 0.4, 8, BOX_COLOR)
    left = x + pad
    for (text, dim), text_width in zip(pieces, widths, strict=True):
      rl.draw_text_ex(font, text, rl.Vector2(left, y + pad / 2), size, 0, DIM_COLOR if dim else TEXT_COLOR)
      left += text_width

  def draw_big(self, rect: rl.Rectangle, ui_state) -> None:
    """comma 3/3X: 20 px under the set speed box (hud_renderer._draw_set_speed: x 60 for 172 wide, y 45, 204 tall)."""
    if pieces := section_pieces(self.section(ui_state)):
      set_width = 200 if ui_state.is_metric else 172
      x = rect.x + 60 + (172 - set_width) // 2
      self._draw(x, rect.y + 45 + 204 + 20, 44, rect.width - x - 40, pieces)

  def draw_mici(self, rect: rl.Rectangle, ui_state, limit) -> None:
    """comma four: under the set speed (MAX at y 109), or under the limit display (limit: its LimitHud) when that went under the set
    speed: the condition of limit_hud.LimitHud.draw_mici (the set speed number in Inter Bold 112 at x 17, then 8 px and 136 px)."""
    if pieces := section_pieces(self.section(ui_state), short=True):
      set_kph = ui_state.sm['carState'].vCruiseCluster
      set_text = str(round(set_kph * (1.0 if ui_state.is_metric else 0.621371))) if 0 < set_kph < 255 else "–"
      under = limit.shown(ui_state) is not None and \
        rect.x + 17 + measure_text_cached(gui_app.font(FontWeight.DISPLAY), set_text, 112).x + 8 + 136 > rect.x + rect.width
      self._draw(rect.x + 9, rect.y + (156 + 112 if under else 150), 28, rect.width - 18, pieces)
