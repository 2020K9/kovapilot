"""The onroad clock drawn where the camera was (KovaParams display.onroad_screen_mode 1, KOVA kova_clockimpl_1203).

Two lines in one block: the time "14:05:33" in Inter Bold and the date "2026.12.03 THU" in Inter Regular, all in English
(janpoo 12/03 17:08: the weekday in the digits' font, kova_clockui_1203), so the clock needs no font of its own. Every digit
sits in a cell as wide as the widest digit, so a changing second never moves the rest of the line. The date uses one fixed
size just under the time width. The block takes a random
place inside the clock area each time the clock appears and moves again every 10 minutes while shown (screen_mode.ClockPlace).
While an alert is drawn the onroad page calls hide_under_alert instead of render (janpoo 12/03 15:55, ① B): nothing is drawn
and the place goes on as if it were, so the clock comes back where it was once the alert is gone.

It draws with raylib's own draw_text_ex (application.py keeps it as rl._orig_draw_text_ex), so a UI language that needs a
fallback font doesn't swap Inter for it. Sizes are scaled by FONT_SCALE like every other text.
"""
import random
import time
from collections.abc import Callable
from typing import NamedTuple

import raylib_nb as rl

from openpilot.kovapilot.display.limit_hud import CAPS_HEIGHT, CAPS_TOP, ink
from openpilot.kovapilot.display.screen_mode import INVALID_DATE_TEXT, WEEKDAYS, ClockPlace, LocalClock, clock_text
from openpilot.system.ui.lib.application import FONT_SCALE, FontWeight, gui_app
from openpilot.system.ui.widgets import Widget

TIME_FONT_SIZE = 80
# Leave a small margin even for MON, the widest weekday. Keep every weekday at the same size.
DATE_FONT_SIZE = 44
# px between the line boxes: Inter's box ends well below its digits and starts well above its capitals. -11 keeps the
# 14 empty rows between the time's digits and the date's that the 30 px date line had (-8 then)
LINE_GAP = -11
TIME_COLOR = rl.Color(220, 220, 220, 255)  # a little darker than white
DATE_COLOR = rl.Color(150, 150, 150, 255)
DIGITS = "0123456789"
# the dates the block must hold, one for each weekday: the digits sit in cells, so only the weekday changes the width
WIDEST_DATES = tuple(f"2026.12.31 {day}" for day in WEEKDAYS)


class Run(NamedTuple):
  font: rl.Font
  text: str
  x: float  # from the start of the line


def _draw_text(font: rl.Font, text: str, x: float, y: float, size: float, color: rl.Color) -> None:
  draw = getattr(rl, "_orig_draw_text_ex", rl.draw_text_ex)
  draw(font, text, rl.Vector2(x, y), size * FONT_SCALE, 0, color)


class ClockView(Widget):
  def __init__(self, rng: random.Random | None = None, clock: LocalClock | None = None, monotonic: Callable[[], float] = time.monotonic):
    super().__init__()
    self._clock = clock if clock is not None else LocalClock()
    self._monotonic = monotonic
    self._place = ClockPlace(rng)
    self._time_font = gui_app.font(FontWeight.DISPLAY)
    self._date_font = gui_app.font(FontWeight.ROMAN)
    self._widths: dict[tuple[int, str, float], float] = {}

    self._text: tuple[str, str] | None = None
    self._time_runs: list[Run] = []
    self._date_runs: list[Run] = []
    self._time_width = 0.0
    self._date_width = 0.0
    self._block: tuple[int, int] | None = None

  @property
  def block_size(self) -> tuple[int, int]:
    """width and height of the two line block (for its widest date)"""
    if self._block is None:
      width = max(self._line_width(self._time_line("00:00:00")), self._line_width(self._date_line(INVALID_DATE_TEXT)),
                  *(self._line_width(self._date_line(date)) for date in WIDEST_DATES))
      height = TIME_FONT_SIZE * FONT_SCALE + LINE_GAP + DATE_FONT_SIZE * FONT_SCALE
      self._block = (int(width + 0.999), int(height + 0.999))
    return self._block

  @property
  def offset(self) -> tuple[int, int]:
    """the block's top left from the clock area's top left"""
    return self._place.offset

  @property
  def text(self) -> tuple[str, str] | None:
    return self._text

  def _width(self, font: rl.Font, text: str, size: float) -> float:
    key = (font.texture.id, text, size)
    if key not in self._widths:
      # the clock's own fonts at their own sizes, never the language fallback that measure_text_cached applies
      self._widths[key] = rl.measure_text_ex(font, text, size * FONT_SCALE, 0).x  # noqa: TID251
    return self._widths[key]

  def _cell(self, font: rl.Font, size: float) -> float:
    return max(self._width(font, digit, size) for digit in DIGITS)

  def _runs(self, text: str, font: rl.Font, size: float) -> tuple[list[Run], float]:
    """one run per character: digits and '-' centered in a widest digit cell, the rest as wide as it is"""
    runs: list[Run] = []
    x = 0.0
    cell = self._cell(font, size)
    for ch in text:
      if ch in DIGITS or ch == "-":
        runs.append(Run(font, ch, x + (cell - self._width(font, ch, size)) / 2))
        x += cell
      else:
        if ch != " ":
          runs.append(Run(font, ch, x))
        x += self._width(font, ch, size)
    return runs, x

  def _time_line(self, text: str) -> tuple[list[Run], float]:
    return self._runs(text, self._time_font, TIME_FONT_SIZE)

  def _date_line(self, text: str) -> tuple[list[Run], float]:
    return self._runs(text, self._date_font, DATE_FONT_SIZE)

  @staticmethod
  def _line_width(line: tuple[list[Run], float]) -> float:
    return line[1]

  def _update_text(self) -> None:
    text = clock_text(self._clock.now())
    if text != self._text:
      self._text = text
      self._time_runs, self._time_width = self._time_line(text[0])
      self._date_runs, self._date_width = self._date_line(text[1])

  def _render(self, rect: rl.Rectangle):
    self._update_text()
    self._draw(rect, self._update_place(rect))

  def _draw(self, rect: rl.Rectangle, offset: tuple[int, int]) -> None:
    block_w, _ = self.block_size
    offset_x, offset_y = offset
    left = round(rect.x) + offset_x
    top = round(rect.y) + offset_y
    time_x = left + round((block_w - self._time_width) / 2)
    for run in self._time_runs:
      _draw_text(run.font, run.text, time_x + round(run.x), top, TIME_FONT_SIZE, TIME_COLOR)
    date_x = left + round((block_w - self._date_width) / 2)
    date_y = top + round(TIME_FONT_SIZE * FONT_SCALE + LINE_GAP)
    for run in self._date_runs:
      _draw_text(run.font, run.text, date_x + round(run.x), date_y, DATE_FONT_SIZE, DATE_COLOR)

  def _update_place(self, rect: rl.Rectangle) -> tuple[int, int]:
    return self._place.update(gui_app.frame, self._monotonic(), (int(rect.width), int(rect.height)), self.block_size)

  def hide_under_alert(self, rect: rl.Rectangle) -> None:
    """A frame the clock is on screen but an alert is drawn (janpoo 12/03 15:55, ① B): nothing is drawn and the place goes on
    as in a drawn frame, so hiding is not appearing anew. The clock comes back where it was when the alert is gone, or where
    a 10 minute move that fell due meanwhile took it."""
    self._update_place(rect)

  def render_clear_of(self, rect: rl.Rectangle, boxes: list[rl.Rectangle]) -> bool:
    """KOVA kova_limithudfix_1211 (janpoo 12/11 12:33:49 '시계 위에 그려도 시계 대신에 ... 원래 위치에 보여도 괜찮어'): a frame the onroad
    page draws its set speed or limit display (boxes: their ink). Placed as in any frame and drawn unless the ink from the time's top
    to the date's baseline overlaps one of boxes; then nothing is drawn, as under an alert, and the clock comes back where it was.
    KOVA: 설정 속도·제한 글자와 겹치면 알림 때처럼 숨김(같은 자리로 돌아옴), 안 겹치면 그림."""
    offset = self._update_place(rect)
    (block_w, block_h), left, top = self.block_size, round(rect.x) + offset[0], round(rect.y) + offset[1]
    time_top = ink(left, top, block_w, TIME_FONT_SIZE).y
    clock = rl.Rectangle(left, time_top, block_w, top + block_h - (1 - CAPS_TOP - CAPS_HEIGHT) * DATE_FONT_SIZE * FONT_SCALE - time_top)
    if any(rl.check_collision_recs(clock, box) for box in boxes):
      return False
    self._update_text()
    self._draw(rect, offset)
    return True
