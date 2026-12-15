"""Onroad screen mode (KovaParams display.onroad_screen_mode) and the clock shown instead of the driving view.

0 Driving: the camera view as before. 1 Clock: the onroad page draws a clock where the camera was (KOVA kova_clockimpl_1203,
janpoo 12/03 14:11): the side panel (engagement wheel, driver monitoring, longitudinal state) and the alert text stay,
the camera, path, HUD and confidence ball are not drawn and the camera frames are not received. While an alert is drawn,
fading out included, the clock is hidden and comes back in the same place (janpoo 12/03 15:55, ① B); route guidance
takes the clock's whole area while it is on (clock_route_view, kova_clockui_1203). Display only: car control never reads this.

The clock follows the comma's own time zone (the OS local time, /etc/localtime) and re-reads it about once a minute, so
a changed time zone shows without restarting the UI. It takes a random place inside its area each time it appears and,
while it stays on screen, moves again every 10 minutes (janpoo 12/03 14:29, ⑧ B). Everything here is plain Python so it
can be tested without a window.
"""
import random
import time
from collections.abc import Callable
from dataclasses import dataclass

from openpilot.common.time_helpers import system_time_valid
from openpilot.kovapilot.config.kova_params import KOVA_PARAMS_KEY

SCREEN_MODE_KEY = "display.onroad_screen_mode"
SCREEN_MODE_DRIVING = 0
SCREEN_MODE_CLOCK = 1
SCREEN_MODES = (SCREEN_MODE_DRIVING, SCREEN_MODE_CLOCK)
DEFAULT_SCREEN_MODE = SCREEN_MODE_DRIVING

# the date line in English, in the digits' font (janpoo 12/03 17:08, kova_clockui_1203); time.struct_time.tm_wday: Monday is 0
WEEKDAYS = ("MON", "TUE", "WED", "THU", "FRI", "SAT", "SUN")
INVALID_TIME_TEXT = "--:--:--"
# until the wall clock is set the clock shows the dashed time only, the date line stays empty
INVALID_DATE_TEXT = ""

TZSET_INTERVAL = 60.0  # s, how often the OS time zone is read again
TIME_VALID_INTERVAL = 1.0  # s, how often the wall clock is checked for being set (GPS/NTP)

# Place: the clock moves to a random place inside its area each time it appears, this far from every edge (px).
CLOCK_MARGIN = 16
# a new place when the clock appears again after this long without being drawn (screen off, another page, a stalled frame)
APPEAR_GAP = 0.5  # s
# while it stays on screen it moves again every this many seconds (janpoo 12/03 14:29, ⑧ B: every 10 minutes)
CLOCK_REPLACE_INTERVAL: float | None = 600.0
# such a move goes at least this far from the place before (px); a few picks, else it stays where it is
REPLACE_MIN_MOVE = 24
REPLACE_TRIES = 8

# Appearance.update results
APPEARED = "appeared"
MOVE = "move"


def screen_mode_from_values(values) -> int:
  """The screen mode from KovaParams values; a missing or invalid value is Driving."""
  if not isinstance(values, dict):
    return DEFAULT_SCREEN_MODE
  mode = values.get(SCREEN_MODE_KEY, DEFAULT_SCREEN_MODE)
  if type(mode) is not int or mode not in SCREEN_MODES:
    return DEFAULT_SCREEN_MODE
  return mode


def load_screen_mode(params) -> int:
  """Display-only reader for the UI. Never raises and never writes Params."""
  try:
    state = params.get(KOVA_PARAMS_KEY)
  except Exception:
    return DEFAULT_SCREEN_MODE
  if not isinstance(state, dict):
    return DEFAULT_SCREEN_MODE
  return screen_mode_from_values(state.get("values"))


def clock_text(local: time.struct_time | None) -> tuple[str, str]:
  """The clock's two lines, 24 hour time with seconds and the date in English: ("14:05:33", "2026.12.03 THU").
  None (the wall clock isn't set yet) gives ("--:--:--", ""): the dashed time only."""
  if local is None:
    return INVALID_TIME_TEXT, INVALID_DATE_TEXT
  return (f"{local.tm_hour:02d}:{local.tm_min:02d}:{local.tm_sec:02d}",
          f"{local.tm_year:04d}.{local.tm_mon:02d}.{local.tm_mday:02d} {WEEKDAYS[local.tm_wday]}")


def _system_time_valid() -> bool:
  return system_time_valid()


class LocalClock:
  """The comma's local time for the clock, or None while the wall clock isn't set (system_time_valid).

  It uses the OS time zone like everything else on the device (no fixed UTC offset). Python reads the zone once, so
  time.tzset() runs again about once a minute: a changed /etc/localtime shows within a minute, without a UI restart."""

  def __init__(self, *, monotonic: Callable[[], float] = time.monotonic, tzset: Callable[[], None] = time.tzset,
               localtime: Callable[[], time.struct_time] = time.localtime, time_valid: Callable[[], bool] = _system_time_valid):
    self._monotonic = monotonic
    self._tzset = tzset
    self._localtime = localtime
    self._time_valid = time_valid
    self._tzset_at: float | None = None
    self._valid_at: float | None = None
    self._valid = False

  def now(self) -> time.struct_time | None:
    t = self._monotonic()
    if self._tzset_at is None or t - self._tzset_at >= TZSET_INTERVAL:
      self._tzset_at = t
      self._tzset()
    if self._valid_at is None or t - self._valid_at >= TIME_VALID_INTERVAL:
      self._valid_at = t
      self._valid = self._time_valid()
    return self._localtime() if self._valid else None


@dataclass(frozen=True)
class Area:
  x: int
  y: int
  width: int
  height: int


def place_block(area: Area, width: int, height: int, rng: random.Random, margin: int = CLOCK_MARGIN) -> tuple[int, int]:
  """Top left of a width x height block at a random whole pixel inside area, at least margin from every edge.
  An axis the block doesn't fit on (with its margins) is centered instead."""
  def axis(start: int, size: int, block: int) -> int:
    free = size - 2 * margin - block
    if free < 0:
      return start + (size - block) // 2
    return start + margin + rng.randint(0, free)
  return axis(area.x, area.width, width), axis(area.y, area.height, height)


def place_block_away(area: Area, width: int, height: int, rng: random.Random, previous: tuple[int, int],
                     min_move: float = REPLACE_MIN_MOVE, tries: int = REPLACE_TRIES, margin: int = CLOCK_MARGIN) -> tuple[int, int]:
  """A random place like place_block at least min_move from previous; after tries picks too close it stays at previous."""
  for _ in range(tries):
    x, y = place_block(area, width, height, rng, margin)
    if (x - previous[0]) ** 2 + (y - previous[1]) ** 2 >= min_move ** 2:
      return x, y
  return previous


class Appearance:
  """When the clock takes a new place.

  APPEARED: it wasn't on screen in the frame just before (another page, Driving mode, route guidance, the screen off, a
  restarted UI). MOVE: it stayed on screen for CLOCK_REPLACE_INTERVAL since its last place. A frame an alert hides the clock
  in still counts as on screen (ClockView.hide_under_alert calls update too, janpoo 12/03 15:55, ① B): the clock comes
  back in the same place, and a move that falls due under the alert shows in the first frame after it."""

  def __init__(self, gap: float = APPEAR_GAP, replace_interval: float | None = CLOCK_REPLACE_INTERVAL):
    self._gap = gap
    self._replace_interval = replace_interval
    self._frame: int | None = None
    self._drawn_at = 0.0
    self._placed_at = 0.0

  def update(self, frame: int, now: float) -> str | None:
    """Call once for every frame the clock is on screen (drawn, or hidden under an alert): APPEARED, MOVE or None (stay)."""
    result = None
    if self._frame is None or frame != self._frame + 1 or now - self._drawn_at > self._gap:
      result = APPEARED
    elif self._replace_interval is not None and now - self._placed_at >= self._replace_interval:
      result = MOVE
    if result is not None:
      self._placed_at = now
    self._frame, self._drawn_at = frame, now
    return result


class ClockPlace:
  """The clock block's top left in its area, in whole pixels: a random place each time the clock appears and, while it stays
  on screen, a move at least REPLACE_MIN_MOVE away every CLOCK_REPLACE_INTERVAL. Always CLOCK_MARGIN inside the area."""

  def __init__(self, rng: random.Random | None = None, appearance: Appearance | None = None):
    self._rng = rng if rng is not None else random.Random()
    self._appearance = appearance if appearance is not None else Appearance()
    self._offset = (0, 0)
    self._placed_for: tuple[int, int, int, int] | None = None

  @property
  def offset(self) -> tuple[int, int]:
    return self._offset

  def update(self, frame: int, now: float, area: tuple[int, int], block: tuple[int, int]) -> tuple[int, int]:
    """Call once for every frame the clock is on screen (drawn, or hidden under an alert) with the area's and the block's
    width and height."""
    event = self._appearance.update(frame, now)
    key = (*area, *block)
    if event == APPEARED or key != self._placed_for:
      self._placed_for = key
      self._offset = place_block(Area(0, 0, *area), *block, self._rng)
    elif event == MOVE:
      self._offset = place_block_away(Area(0, 0, *area), *block, self._rng, self._offset)
    return self._offset
