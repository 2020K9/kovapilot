"""Route guidance on the clock page (KovaParams display.onroad_screen_mode 1, KOVA kova_clockui_1203).

janpoo 12/03 17:08-17:10: in clock mode route guidance takes the clock's whole area right of the side panel, instead of the
261 px route panel the driving page shows at its right edge. The maneuver arrow and the distance to the maneuver are the
largest things in the area, the ETA (remaining time and distance) is a small line below them, and GPS fix, route and map
frames are three small icons instead of words, in the route panel's own colors for its status lines: green when there,
grey when not. Waiting for a route shows one large grey route icon instead of the arrow and the distance. Text is numbers and
units only ("the screen is small, so words on it don't mean much").

Everything shown comes from the route panel the onroad page has anyway (NavigationPanel): its map frame client, routing and
map_ready, the arrow for each maneuver (maneuver_arrow), format_distance and eta_text, so both pages always agree. Like the
clock it draws Inter with raylib's own draw_text_ex, never the UI language's fallback font, and the distance's digits sit in
cells as wide as the widest digit, so the number doesn't shake while it counts down. The icons are raylib shapes: the
repository has no GPS, route or map icon to reuse.
"""
from typing import NamedTuple

import raylib_nb as rl

from openpilot.kovapilot.display.screen_mode import CLOCK_MARGIN
from openpilot.selfdrive.navigation.helpers import latest_gps_source
from openpilot.selfdrive.ui.mici.onroad.navigation import NavigationPanel, eta_text, format_distance, maneuver_arrow
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.lib.application import FONT_SCALE, FontWeight, gui_app
from openpilot.system.ui.widgets import Widget

MARGIN = CLOCK_MARGIN  # px kept free at every edge of the area, as around the clock
# The arrow: maneuver_arrow's points (the route panel draws them at 1.4 px per unit with a 7 px stroke) at ARROW_SCALE px per
# unit with the same stroke for the size. Its box holds the turn arrow's ink, stroke included: x -11.5..11.5, y -17.5..16.5.
ARROW_SCALE = 4.0
ARROW_STROKE = 5.0  # units (7 px at 1.4)
ARROW_BOX = (-11.5, -17.5, 23.0, 34.0)  # left, top, width and height in units
ARROW_GAP = 20  # px between the arrow's box and the distance
# The distance: the number in Inter Bold with every digit in a widest digit cell and the unit smaller on the same baseline.
# Every text format_distance gives under 100 km (100 mi) fits its box at these sizes (the widest is "1000 m"); from 100 km
# (100 mi) on the number has a fourth digit and shrinks to fit (87 for km, 90 for mi), never below DISTANCE_MIN_FONT_SIZE.
DISTANCE_FONT_SIZE = 100
UNIT_FONT_SIZE = 44
UNIT_GAP = 12  # px between the number and the unit at DISTANCE_FONT_SIZE
DISTANCE_MIN_FONT_SIZE = 40
# The bottom row: the ETA at the left, the GPS fix, route and map frame icons at the right.
ROW_HEIGHT = 30  # px, also the icons' size
ROW_GAP = 12  # px between the row and the arrow and distance above it
ICON_GAP = 12
ETA_FONT_SIZE = 30  # every ETA up to 999 min and 999.9 km (621.3 mi) fits at it; a wider one shrinks to fit
ETA_MIN_FONT_SIZE = 16
WAITING_ICON_SIZE = 120
# Inter's vertical metrics (hhea ascender 2728 and descender -680, OS/2 cap height 2048): raylib's line box runs from the
# ascender to the descender, so the baseline is 0.80 of the way down and the digits are 0.60 of the box tall.
BASELINE = 2728 / 3408
CAP_HEIGHT = 2048 / 3408
NUMBER_COLOR = rl.Color(220, 220, 220, 255)  # the clock's time
ETA_COLOR = rl.Color(150, 150, 150, 255)  # the clock's date
DIGITS = "0123456789"

# The icons on a 24 unit grid (y down), lines with round joins.
ICON_STROKE = 2.2  # units
GPS_RING = (6.2, 8.4)  # a target: inner and outer radius of the ring, four ticks and a dot
GPS_TICKS = (((12, 0.8), (12, 4.6)), ((12, 19.4), (12, 23.2)), ((0.8, 12), (4.6, 12)), ((19.4, 12), (23.2, 12)))
GPS_DOT = 3.0
ROUTE_PATH = ((6, 18), (6, 12), (18, 12), (18, 6))  # a path from a start dot (bottom left) to an end dot (top right)
ROUTE_DOT = 3.2
MAP_OUTLINE = ((3, 6), (9, 3.5), (15, 6), (21, 3.5), (21, 18), (15, 20.5), (9, 18), (3, 20.5), (3, 6))  # a map folded twice
MAP_FOLDS = (((9, 3.5), (9, 18)), ((15, 6), (15, 20.5)))


class Layout(NamedTuple):
  arrow: rl.Rectangle
  distance: rl.Rectangle
  eta: rl.Rectangle
  icons: tuple[rl.Rectangle, ...]  # GPS fix, route, map frames
  waiting: rl.Rectangle  # the large route icon while waiting for a route


def layout(rect: rl.Rectangle) -> Layout:
  """Where everything goes in the clock area rect, in whole pixels, MARGIN inside every edge."""
  left, top = round(rect.x) + MARGIN, round(rect.y) + MARGIN
  right, bottom = round(rect.x + rect.width) - MARGIN, round(rect.y + rect.height) - MARGIN
  row = bottom - ROW_HEIGHT
  icons = tuple(rl.Rectangle(right - (3 - i) * ROW_HEIGHT - (2 - i) * ICON_GAP, row, ROW_HEIGHT, ROW_HEIGHT) for i in range(3))
  eta = rl.Rectangle(left, row, icons[0].x - ICON_GAP - left, ROW_HEIGHT)
  main = row - ROW_GAP - top  # the height above the row
  # KOVA kova_limithudfix_1211: in a lower area (below the set speed and limit display on the clock page) the arrow and the waiting
  # icon shrink to the height above the row. KOVA: 낮은 칸(설정 속도·제한 표시 밑)에선 화살표·기다림 아이콘을 줄 위 높이로 줄임.
  scale = min(ARROW_SCALE, main / ARROW_BOX[3])
  arrow_w, arrow_h = round(ARROW_BOX[2] * scale), round(ARROW_BOX[3] * scale)
  arrow = rl.Rectangle(left, top + (main - arrow_h) // 2, arrow_w, arrow_h)
  distance = rl.Rectangle(left + arrow_w + ARROW_GAP, top, right - left - arrow_w - ARROW_GAP, main)
  waiting_size = min(WAITING_ICON_SIZE, main)
  waiting = rl.Rectangle(round(rect.x + (rect.width - waiting_size) / 2), top + (main - waiting_size) // 2, waiting_size, waiting_size)
  return Layout(arrow, distance, eta, icons, waiting)


def _draw_text(font: rl.Font, text: str, x: float, y: float, size: float, color: rl.Color) -> None:
  draw = getattr(rl, "_orig_draw_text_ex", rl.draw_text_ex)
  draw(font, text, rl.Vector2(x, y), size * FONT_SCALE, 0, color)


def _polyline(points, scale: float, x: float, y: float, stroke: float, color: rl.Color) -> None:
  """thick segments through points (grid units from x, y, scale px each) with round joins, as the route panel's arrow"""
  vectors = [rl.Vector2(x + scale * px, y + scale * py) for px, py in points]
  for a, b in zip(vectors[:-1], vectors[1:], strict=True):
    rl.draw_line_ex(a, b, stroke, color)
  for vector in vectors:
    rl.draw_circle_v(vector, stroke / 2, color)


def draw_gps_icon(box: rl.Rectangle, color: rl.Color) -> None:
  s = box.width / 24
  center = rl.Vector2(box.x + 12 * s, box.y + 12 * s)
  rl.draw_ring(center, GPS_RING[0] * s, GPS_RING[1] * s, 0, 360, 48, color)
  for a, b in GPS_TICKS:
    rl.draw_line_ex(rl.Vector2(box.x + a[0] * s, box.y + a[1] * s), rl.Vector2(box.x + b[0] * s, box.y + b[1] * s), ICON_STROKE * s, color)
  rl.draw_circle_v(center, GPS_DOT * s, color)


def draw_route_icon(box: rl.Rectangle, color: rl.Color) -> None:
  s = box.width / 24
  _polyline(ROUTE_PATH, s, box.x, box.y, ICON_STROKE * s, color)
  for px, py in (ROUTE_PATH[0], ROUTE_PATH[-1]):
    rl.draw_circle_v(rl.Vector2(box.x + px * s, box.y + py * s), ROUTE_DOT * s, color)


def draw_map_icon(box: rl.Rectangle, color: rl.Color) -> None:
  s = box.width / 24
  _polyline(MAP_OUTLINE, s, box.x, box.y, ICON_STROKE * s, color)
  for fold in MAP_FOLDS:
    _polyline(fold, s, box.x, box.y, ICON_STROKE * s, color)


class ClockRouteView(Widget):
  """The clock page's route guidance, drawn in the clock's area while route guidance is on."""

  def __init__(self, panel: NavigationPanel):
    super().__init__()
    self._panel = panel
    self._font = gui_app.font(FontWeight.BOLD)
    self._widths: dict[tuple[str, float], float] = {}
    self._sizes: dict[tuple[str, float], int] = {}

  def statuses(self) -> tuple[bool, bool, bool]:
    """GPS fix, route and map frames, read as the route panel reads them for its status lines"""
    return latest_gps_source(ui_state.sm) is not None, self._panel.routing, self._panel.map_ready

  def _update_state(self):
    # the route panel's map frame client (mapsd's VISION_STREAM_MAP, not a camera) keeps map_ready current while the panel
    # itself isn't drawn
    self._panel._update_state()

  def _width(self, text: str, size: float) -> float:
    key = (text, size)
    if key not in self._widths:
      # Inter at the view's own sizes, never the language fallback that measure_text_cached applies
      self._widths[key] = rl.measure_text_ex(self._font, text, size * FONT_SCALE, 0).x  # noqa: TID251
    return self._widths[key]

  def _text_width(self, text: str, size: float) -> float:
    # raylib adds glyph advances up (no kerning), so per character widths keep the cache small
    return sum(self._width(ch, size) for ch in text)

  def _cell(self, size: float) -> float:
    return max(self._width(digit, size) for digit in DIGITS)

  def distance_width(self, text: str, size: int) -> float:
    """the distance's width at size: the number (every digit a cell), the gap and the unit"""
    number, _, unit = text.rpartition(" ")
    scale = size / DISTANCE_FONT_SIZE
    cell = self._cell(size)
    return sum(cell if ch in DIGITS else self._width(ch, size) for ch in number) + UNIT_GAP * scale + self._width(unit, UNIT_FONT_SIZE * scale)

  def distance_size(self, text: str, width: float) -> int:
    """DISTANCE_FONT_SIZE, or for a distance wider than width at it the largest size that fits, down to DISTANCE_MIN_FONT_SIZE"""
    shape = "".join("0" if ch in DIGITS else ch for ch in text)  # digits sit in cells: the width depends on the shape only
    key = (shape, width)
    if key not in self._sizes:
      size = DISTANCE_FONT_SIZE
      while size > DISTANCE_MIN_FONT_SIZE and self.distance_width(shape, size) > width:
        size -= 1
      self._sizes[key] = size
    return self._sizes[key]

  def eta_size(self, text: str, width: float) -> int:
    """ETA_FONT_SIZE, or for an ETA wider than width at it the largest size that fits, down to ETA_MIN_FONT_SIZE"""
    size = ETA_FONT_SIZE
    while size > ETA_MIN_FONT_SIZE and self._text_width(text, size) > width:
      size -= 1
    return size

  def _render(self, rect: rl.Rectangle):
    box = layout(rect)
    gps, routing, map_ready = self.statuses()
    accent, muted = self._panel._accent, self._panel._muted
    if routing:
      instruction = ui_state.sm['navInstruction']
      self._draw_arrow(box.arrow, instruction.maneuverModifier, accent)
      self._draw_distance(box.distance, format_distance(max(0, instruction.maneuverDistance)))
      self._draw_eta(box.eta, eta_text(instruction))
    else:
      draw_route_icon(box.waiting, muted)  # waiting for a route
    for icon, draw, ok in zip(box.icons, (draw_gps_icon, draw_route_icon, draw_map_icon), (gps, routing, map_ready), strict=True):
      draw(icon, accent if ok else muted)

  def _draw_arrow(self, box: rl.Rectangle, modifier: str, color: rl.Color) -> None:
    scale = box.height / ARROW_BOX[3]  # KOVA kova_limithudfix_1211: ARROW_SCALE, less in a lower area (layout)
    x, y = box.x - ARROW_BOX[0] * scale, box.y - ARROW_BOX[1] * scale
    _polyline(maneuver_arrow(modifier), scale, x, y, ARROW_STROKE * scale, color)

  def _draw_distance(self, box: rl.Rectangle, text: str) -> None:
    number, _, unit = text.rpartition(" ")
    # KOVA kova_limithudfix_1211: the digits no taller than the box either (a lower area), not under DISTANCE_MIN_FONT_SIZE as before
    size = min(self.distance_size(text, box.width), max(DISTANCE_MIN_FONT_SIZE, int(box.height / (CAP_HEIGHT * FONT_SCALE))))
    scale = size / DISTANCE_FONT_SIZE
    line = size * FONT_SCALE
    baseline = box.y + box.height / 2 + CAP_HEIGHT * line / 2  # the digits centered in the box
    y = round(baseline - BASELINE * line)
    x = box.x
    cell = self._cell(size)
    for ch in number:
      width = self._width(ch, size)
      if ch in DIGITS:
        _draw_text(self._font, ch, round(x + (cell - width) / 2), y, size, NUMBER_COLOR)
        x += cell
      else:
        _draw_text(self._font, ch, round(x), y, size, NUMBER_COLOR)
        x += width
    unit_size = UNIT_FONT_SIZE * scale
    _draw_text(self._font, unit, round(x + UNIT_GAP * scale), round(baseline - BASELINE * unit_size * FONT_SCALE), unit_size, NUMBER_COLOR)

  def _draw_eta(self, box: rl.Rectangle, text: str) -> None:
    size = self.eta_size(text, box.width)
    line = size * FONT_SCALE
    baseline = box.y + box.height / 2 + CAP_HEIGHT * line / 2
    _draw_text(self._font, text, box.x, round(baseline - BASELINE * line), size, ETA_COLOR)
