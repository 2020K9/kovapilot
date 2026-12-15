"""시계 화면을 창 없이 실제로 그려 봄: 시계 모드에선 카메라 영상을 받지 않음(경고·길 안내 때도), 경고가 그려지는 동안(사라지는
중 포함)은 시계 글자 픽셀 0·걷히면 같은 자리(새로 뜬 것 아님, 그사이 10분 옮김 때가 오면 걷힌 뒤 옮긴 자리), 길 안내 중엔 길 안내,
시계는 여백 안 무작위 자리·새로 뜰 때만 자리 바꿈, 숫자 칸 폭 고정, 날짜 줄은 영문이고 앱의 Inter 글꼴만 씀(한글 글꼴 없음),
날짜 줄은 시각 줄 너비만큼(가장 넓은 요일에도 여백이 남는 고정 크기).
kova_clockimpl_1203, kova_clockpush_1203, kova_clockui_1203, kova_clockdate_1203.

The mici onroad page drawn headless with the real widgets: in clock mode the camera clients are never asked for a frame
(also with alerts and route guidance), while an alert is drawn (fading out too) the clock adds no pixel and it comes back
in the same place (not anew; a move due meanwhile shows after the alert, janpoo 12/03 15:55 ① B), route guidance takes the
clock's place, the clock ink stays inside the margins, it moves only when newly shown, the digits keep their cells and the
clock draws its English date with the app's Inter fonts only (no Hangul font, janpoo 12/03 17:08), the date line slightly narrower than
the time line (janpoo 12/03 21:32).
"""
import os
import random
import time

import numpy as np
import pytest

import raylib_nb as rl

from openpilot.cereal import log, messaging
from openpilot.kovapilot.display import screen_mode
from openpilot.kovapilot.display.screen_mode import (APPEARED, CLOCK_MARGIN, MOVE, REPLACE_MIN_MOVE, SCREEN_MODE_CLOCK, SCREEN_MODE_DRIVING,
                                                     WEEKDAYS, Appearance, ClockPlace, LocalClock)
from openpilot.selfdrive.ui.mici.onroad import SIDE_PANEL_WIDTH
from openpilot.selfdrive.ui.mici.onroad import clock_view
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.lib.application import FontWeight, gui_app

pytestmark = pytest.mark.skipif(os.environ.get("RAYLIB_BACKEND") != "headless", reason="draws with the headless raylib backend")

AlertSize = log.SelfdriveState.AlertSize
AlertStatus = log.SelfdriveState.AlertStatus
W, H = 536, 240
RECT = rl.Rectangle(0, 0, W, H)
# a fixed moment for pixel comparisons: 2026-12-03 (Thursday) 14:05:33
FIXED = time.struct_time((2026, 12, 3, 14, 5, 33, 3, 337, 0))
# one alert of each status: caution (orange), critical (red) and normal (black background)
ALERTS = {
  "userPrompt": ("take control", "steer now", AlertSize.mid, AlertStatus.userPrompt),
  "critical": ("TAKE CONTROL IMMEDIATELY", "steering unavailable", AlertSize.full, AlertStatus.critical),
  "normal": ("lane change", "", AlertSize.small, AlertStatus.normal),
}


class CountingClient:
  """stands in for a connected camera VisionIpcClient and counts the frames asked for"""
  def __init__(self):
    self.recv_calls = 0
    self.num_buffers = 4

  def is_connected(self):
    return True

  def connect(self, block):
    return True

  def recv(self, timeout_ms=0):
    self.recv_calls += 1


@pytest.fixture(scope="module")
def app():
  if not rl.is_window_ready():
    gui_app.init_window("test_clock_view")
  rl.set_target_fps(0)
  frames = gui_app.render()
  yield frames


@pytest.fixture(scope="module")
def sm():
  return messaging.SubMaster(list(ui_state.sm.services))


def _put(sm, name, msg):
  sm.data[name] = getattr(msg, name)
  sm.updated[name] = sm.seen[name] = sm.valid[name] = sm.alive[name] = True
  sm.recv_frame[name] = sm.frame
  sm.recv_time[name] = time.monotonic()
  sm.logMonoTime[name] = time.monotonic_ns()


class Drive:
  """what the onroad page sees each frame: an alert or none, route guidance or none"""
  def __init__(self, sm):
    self.sm = sm
    self.alert: tuple[str, str, int, int] | None = None
    self.route = False

  def feed(self):
    sm = self.sm
    for name in sm.updated:
      sm.updated[name] = False
    ss = messaging.new_message("selfdriveState")
    if self.alert is not None:
      text1, text2, size, status = self.alert
      ss.selfdriveState.alertText1, ss.selfdriveState.alertText2 = text1, text2
      ss.selfdriveState.alertSize, ss.selfdriveState.alertStatus = size, status
      ss.selfdriveState.alertType = "testAlert/warning"
    _put(sm, "selfdriveState", ss)
    cs = messaging.new_message("carState")
    cs.carState.vEgo = 20.0
    _put(sm, "carState", cs)
    if self.route:
      nav = messaging.new_message("navInstruction")
      nav.navInstruction.maneuverDistance = 350.0
      nav.navInstruction.maneuverModifier = "left"
      _put(sm, "navInstruction", nav)
    else:
      sm.valid["navInstruction"] = sm.alive["navInstruction"] = False
    ui_state.navigation_enabled = ui_state.nav_destination_set = self.route
    sm.frame += 1


@pytest.fixture
def page(app, sm, monkeypatch):
  from openpilot.selfdrive.ui.mici.onroad.augmented_road_view import AugmentedRoadView
  sm.frame = 1
  monkeypatch.setattr(ui_state, "sm", sm)
  monkeypatch.setattr(ui_state, "started", True)
  monkeypatch.setattr(ui_state, "ignition", True)
  monkeypatch.setattr(ui_state, "started_time", time.monotonic())
  monkeypatch.setattr(ui_state, "_started_frame", 0)
  monkeypatch.setattr(ui_state, "screen_mode", SCREEN_MODE_CLOCK)
  monkeypatch.setattr(ui_state, "navigation_enabled", False)
  monkeypatch.setattr(ui_state, "nav_destination_set", False)
  others = []

  def new_view():
    view = AugmentedRoadView()
    view.set_rect(RECT)
    cameras = {stream: CountingClient() for stream in view._clients}
    view._clients = cameras
    view.client = cameras[view.stream_type]
    others.append(view)
    return view, cameras

  view, cameras = new_view()
  view._clock_view._place = ClockPlace(random.Random(1203))
  view._clock_view._clock = LocalClock(localtime=lambda: FIXED, time_valid=lambda: True)
  drive = Drive(sm)
  places = []
  real_place = screen_mode.place_block

  def place(*args, **kwargs):
    places.append(real_place(*args, **kwargs))
    return places[-1]

  monkeypatch.setattr(screen_mode, "place_block", place)
  clocks = []
  real_clock_render = view._clock_view.render

  def clock_render(rect=None):
    clocks.append(gui_app.frame)
    return real_clock_render(rect)

  monkeypatch.setattr(view._clock_view, "render", clock_render)
  covered = []
  real_hide = getattr(view._clock_view, "hide_under_alert", None)  # None in the code before ① B (the clock drawn under alerts)
  if real_hide is not None:
    def hide_under_alert(rect):
      covered.append(gui_app.frame)
      return real_hide(rect)

    monkeypatch.setattr(view._clock_view, "hide_under_alert", hide_under_alert)

  def frame(draw=True, target=None):
    """one app frame: the page (or another page, target) is drawn, or nothing as if another page were shown;
    returns the screen, top row first"""
    next(app)
    drive.feed()
    if draw:
      (target or view).render(RECT)
    return np.flipud(rl.cpu.screen()[..., :3]).copy()

  frame.new_view = new_view
  yield view, drive, frame, cameras, places, clocks, covered
  for other in others:
    other.close()


def recv_calls(cameras):
  return sum(c.recv_calls for c in cameras.values())


def glyph_frames(monkeypatch) -> list[int]:
  """the app frames in which the clock drew a glyph (every clock pixel comes from clock_view._draw_text)"""
  frames = []
  real_draw = clock_view._draw_text

  def draw(*args):
    frames.append(gui_app.frame)
    real_draw(*args)

  monkeypatch.setattr(clock_view, "_draw_text", draw)
  return frames


def fade_out(view, step) -> list[np.ndarray]:
  """the frames after the alert went away while the alert renderer still keeps it (fading out)"""
  screens = []
  while view._alert_renderer._prev_alert is not None:
    screens.append(step())
    assert len(screens) < 100
  return screens


def ink_box(screen):
  """bounding box (x0, y0, x1, y1) of every non black pixel right of the side panel"""
  area = screen[:, SIDE_PANEL_WIDTH:].max(axis=2)
  ys, xs = np.nonzero(area)
  if len(xs) == 0:
    return None
  return xs.min() + SIDE_PANEL_WIDTH, ys.min(), xs.max() + SIDE_PANEL_WIDTH + 1, ys.max() + 1


def test_clock_mode_never_asks_the_camera_for_a_frame(page):
  view, drive, frame, cameras, _, clocks, covered = page
  for _ in range(40):
    frame()
  drive.alert = ALERTS["userPrompt"]
  for _ in range(40):
    frame()
  drive.alert = ("TAKE CONTROL IMMEDIATELY", "", AlertSize.full, AlertStatus.critical)
  for _ in range(40):
    frame()
  drive.alert = None
  drive.route = True
  for _ in range(40):
    frame()
  assert recv_calls(cameras) == 0
  # drawn before the alerts, hidden under them (fading out too), then route guidance
  assert len(clocks) == 40 and len(covered) > 80
  # Driving still receives (and the counter counts)
  drive.route = False
  ui_state.screen_mode = SCREEN_MODE_DRIVING
  for _ in range(5):
    frame()
  assert recv_calls(cameras) == 5


def test_clock_ink_stays_inside_the_margins_at_every_place(page):
  view, drive, frame, _, places, _, _ = page
  boxes = set()
  for _ in range(25):
    frame(draw=False)  # away: the next drawn frame shows the clock anew
    for _ in range(3):
      screen = frame()
    box = ink_box(screen)
    assert box is not None
    x0, y0, x1, y1 = box
    assert x0 >= SIDE_PANEL_WIDTH + CLOCK_MARGIN and x1 <= W - CLOCK_MARGIN, box
    assert y0 >= CLOCK_MARGIN and y1 <= H - CLOCK_MARGIN, box
    boxes.add(box)
  assert len(places) == 25
  assert len(set(places)) > 15 and len(boxes) > 15


@pytest.mark.parametrize("kind", sorted(ALERTS))
def test_an_alert_hides_the_clock_and_it_comes_back_in_the_same_place(page, monkeypatch, kind):
  # ① B: no clock pixel while the alert is drawn, fading out included; the same place afterwards, not shown anew
  view, drive, frame, cameras, places, clocks, covered = page
  glyphs = glyph_frames(monkeypatch)
  for _ in range(10):
    frame()
  offset = view._clock_view.offset
  quiet = frame()
  assert glyphs[-1] == gui_app.frame
  drive.alert = ALERTS[kind]
  shown, alert_frames = [], []
  for _ in range(30):
    shown.append(frame())
    alert_frames.append(gui_app.frame)
  drive.alert = None

  def step():
    screen = frame()
    alert_frames.append(gui_app.frame)
    return screen

  fading = fade_out(view, step)
  after = frame()
  assert len(fading) >= 3 and fading[0][:, SIDE_PANEL_WIDTH:].max() > 0  # the alert was still drawn while fading out
  assert not set(glyphs) & set(alert_frames)  # not one clock glyph under the alert
  assert set(alert_frames) <= set(covered) and not set(clocks) & set(alert_frames)
  assert glyphs[-1] == gui_app.frame  # drawn again right after
  assert len(places) == 1 and view._clock_view.offset == offset
  assert np.array_equal(quiet[:, SIDE_PANEL_WIDTH:], after[:, SIDE_PANEL_WIDTH:])
  assert recv_calls(cameras) == 0

  # pixel for pixel the alert alone: a second page that never draws its clock, fed the same frames
  ref, _ = frame.new_view()
  monkeypatch.setattr(ref._clock_view, "_render", lambda rect: None)
  for _ in range(11):
    frame(target=ref)
  drive.alert = ALERTS[kind]
  ref_shown = [frame(target=ref) for _ in range(30)]
  drive.alert = None
  ref_fading = [frame(target=ref) for _ in range(len(fading))]
  for got, want in zip(shown + fading, ref_shown + ref_fading, strict=True):
    assert np.array_equal(got[:, SIDE_PANEL_WIDTH:], want[:, SIDE_PANEL_WIDTH:])
  assert ref_shown[-1][:, SIDE_PANEL_WIDTH:].max() > 0  # the reference does draw the alert


def test_a_move_due_under_an_alert_shows_once_the_alert_is_gone(page, monkeypatch):
  # ⑧ B with ① B: the real interval is 10 minutes, here 2 s of a fake clock at 20 frames a second; the alert covers the 2 s mark
  view, drive, frame, cameras, places, clocks, covered = page
  glyphs = glyph_frames(monkeypatch)
  now = [0.0]
  view._clock_view._monotonic = lambda: now[0]
  view._clock_view._place = ClockPlace(random.Random(9), Appearance(replace_interval=2.0))
  appearance = view._clock_view._place._appearance
  events = []
  real_update = appearance.update

  def update(frame_no, t):
    events.append(real_update(frame_no, t))
    return events[-1]

  monkeypatch.setattr(appearance, "update", update)
  tick = [0]

  def step():
    now[0] = tick[0] * 0.05
    tick[0] += 1
    return frame()

  for _ in range(20):  # 0.00 .. 0.95 s
    quiet = step()
  before = view._clock_view.offset
  drive.alert = ALERTS["userPrompt"]
  hidden = []

  def hidden_step():
    screen = step()
    hidden.append(gui_app.frame)
    return screen

  for _ in range(30):  # 1.00 .. 2.45 s: the move falls due at 2.00 s (the 41st frame)
    hidden_step()
  drive.alert = None
  fade_out(view, hidden_step)
  after = step()
  moved = view._clock_view.offset
  assert events[0] == APPEARED and events.count(APPEARED) == 1  # hidden under the alert is not appearing anew
  assert events.count(MOVE) == 1 and events.index(MOVE) == 40  # the move fell due under the alert
  assert not set(glyphs) & set(hidden) and set(hidden) <= set(covered)
  # ... and shows in the first frame after it, at least REPLACE_MIN_MOVE away and inside the margins
  assert glyphs[-1] == gui_app.frame and moved != before
  assert (moved[0] - before[0]) ** 2 + (moved[1] - before[1]) ** 2 >= REPLACE_MIN_MOVE ** 2
  x0, y0, x1, y1 = ink_box(after)
  assert x0 >= SIDE_PANEL_WIDTH + CLOCK_MARGIN and x1 <= W - CLOCK_MARGIN and y0 >= CLOCK_MARGIN and y1 <= H - CLOCK_MARGIN
  assert not np.array_equal(quiet[:, SIDE_PANEL_WIDTH:], after[:, SIDE_PANEL_WIDTH:])
  # the next move counts from the move made under the alert (4.00 s, the 81st frame)
  while tick[0] <= 81:
    step()
  assert events.count(MOVE) == 2 and events.index(MOVE, 41) == 80
  assert recv_calls(cameras) == 0


def test_route_guidance_takes_the_clocks_place_and_the_clock_comes_back_anew(page, monkeypatch):
  # kova_clockui_1203: the clock page's own route view across the clock's area, not the driving page's route panel
  view, drive, frame, cameras, places, clocks, _ = page
  panel_draws = []
  real_panel_render = view._navigation.render
  monkeypatch.setattr(view._navigation, "render", lambda rect=None: panel_draws.append(gui_app.frame) or real_panel_render(rect))
  for _ in range(5):
    frame()
  assert len(places) == 1
  drive.route = True
  drawn = len(clocks)
  for _ in range(20):
    screen = frame()
  assert len(clocks) == drawn  # no clock while route guidance is shown
  assert panel_draws == []  # nor the route panel
  assert not (screen.reshape(-1, 3) == (7, 13, 18)).all(axis=1).any()  # not one pixel of the panel's background
  x0, y0, x1, y1 = ink_box(screen)  # the route view, inside the clock's margins and across its area
  assert x0 >= SIDE_PANEL_WIDTH + CLOCK_MARGIN and x1 <= W - CLOCK_MARGIN and y0 >= CLOCK_MARGIN and y1 <= H - CLOCK_MARGIN
  assert x1 - x0 > (W - SIDE_PANEL_WIDTH) * 3 / 4
  drive.route = False
  for _ in range(5):
    frame()
  assert len(places) == 2  # the clock appeared again: a new place
  assert recv_calls(cameras) == 0


def test_a_new_place_only_when_the_clock_is_newly_shown(page):
  view, drive, frame, _, places, _, _ = page
  for _ in range(200):
    frame()
  assert len(places) == 1
  frame(draw=False)  # another page for a frame
  frame()
  assert len(places) == 2
  ui_state.screen_mode = SCREEN_MODE_DRIVING
  for _ in range(5):
    frame()
  ui_state.screen_mode = SCREEN_MODE_CLOCK
  frame()
  assert len(places) == 3
  drive.alert = ("take control", "", AlertSize.small, AlertStatus.normal)
  for _ in range(20):
    frame()
  drive.alert = None
  for _ in range(20):
    frame()
  assert len(places) == 3


def test_time_not_set_yet_shows_dashes(page, monkeypatch):
  # the dashed time only, the date line empty (janpoo 12/03 17:08: no Korean words on the clock)
  view, drive, frame, _, _, _, _ = page
  monkeypatch.setattr(view._clock_view, "_clock", LocalClock(time_valid=lambda: False))
  glyphs = []
  real_draw = clock_view._draw_text
  monkeypatch.setattr(clock_view, "_draw_text", lambda font, text, *args: glyphs.append(text) or real_draw(font, text, *args))
  screen = frame()
  assert view._clock_view.text == ("--:--:--", "")
  assert "".join(glyphs) == "--:--:--"
  x0, y0, x1, y1 = ink_box(screen)
  assert x0 >= SIDE_PANEL_WIDTH + CLOCK_MARGIN and x1 <= W - CLOCK_MARGIN and y0 >= CLOCK_MARGIN and y1 <= H - CLOCK_MARGIN


def test_the_clock_follows_the_os_time_zone(page, monkeypatch):
  view, drive, frame, _, _, _, _ = page
  old = os.environ.get("TZ")
  try:
    for zone, offset in (("UTC", 0), ("Asia/Seoul", 9)):
      os.environ["TZ"] = zone
      monkeypatch.setattr(view._clock_view, "_clock", LocalClock(time_valid=lambda: True))
      frame()
      shown = int(view._clock_view.text[0][:2])
      assert shown == (time.gmtime().tm_hour + offset) % 24 or shown == (time.gmtime().tm_hour + offset - 1) % 24
  finally:
    if old is None:
      os.environ.pop("TZ", None)
    else:
      os.environ["TZ"] = old
    time.tzset()


def test_digits_keep_their_cells(page):
  view, _, frame, _, _, _, _ = page
  frame()
  clock = view._clock_view
  lines = [clock._time_line(t) for t in ("00:00:00", "11:11:11", "23:59:59", "18:47:05", "--:--:--")]
  widths = {round(width, 3) for _, width in lines}
  colons = {tuple(round(run.x, 3) for run in runs if run.text == ":") for runs, _ in lines}
  assert len(widths) == 1 and len(colons) == 1
  # the date: the same width for every date of a weekday, the block holds the widest weekday
  for day in WEEKDAYS:
    dates = [clock._date_line(f"{d} {day}") for d in ("2026.01.01", "2026.11.11", "2027.12.31", "2028.02.29")]
    assert len({round(width, 3) for _, width in dates}) == 1
  widest_dates = [clock._date_line(f"2026.12.31 {day}") for day in WEEKDAYS]
  assert clock.block_size[0] >= max(width for _, width in lines + widest_dates)


def line_inks(screen):
  """the clock's two lines as ink boxes (x0, y0, x1, y1), top first: runs of rows with ink right of the side panel"""
  area = screen[:, SIDE_PANEL_WIDTH:].max(axis=2)
  rows = np.nonzero(area.max(axis=1))[0]
  groups = np.split(rows, np.nonzero(np.diff(rows) > 1)[0] + 1)
  boxes = []
  for group in groups:
    xs = np.nonzero(area[group[0]:group[-1] + 1].max(axis=0))[0]
    boxes.append((xs.min() + SIDE_PANEL_WIDTH, group[0], xs.max() + SIDE_PANEL_WIDTH + 1, group[-1] + 1))
  return boxes


def test_the_date_line_is_as_wide_as_the_time_line(page, monkeypatch):
  # The chosen size keeps even Monday inside the time line without stretching.
  view, drive, frame, _, _, _, _ = page
  frame()
  clock = view._clock_view
  time_width = clock._line_width(clock._time_line("00:00:00"))

  def widest(size):
    return max(clock._runs(date, clock._date_font, size)[1] for date in clock_view.WIDEST_DATES)

  assert clock_view.DATE_FONT_SIZE == 44
  assert widest(clock_view.DATE_FONT_SIZE) < time_width
  sizes = []
  real_draw = clock_view._draw_text
  monkeypatch.setattr(clock_view, "_draw_text", lambda font, text, x, y, size, color: sizes.append((text, size)) or
                      real_draw(font, text, x, y, size, color))
  widths = {}
  for day in range(30, 37):  # 2026-11-30 (Monday) .. 12-06 (Sunday), at midnight: the time's widest drawn digits
    month, mday = (11, day) if day <= 30 else (12, day - 30)
    local = time.struct_time((2026, month, mday, 0, 0, 0, (day - 30) % 7, 334 + day - 30, 0))
    monkeypatch.setattr(view._clock_view, "_clock", LocalClock(localtime=lambda local=local: local, time_valid=lambda: True))
    sizes.clear()
    screen = frame()
    weekday = clock.text[1][-3:]
    assert clock.text[0] == "00:00:00" and weekday == WEEKDAYS[(day - 30) % 7]
    # one size per line, the same every day: the time's 8 characters, then the date's 13 (the space is not drawn)
    assert [size for _, size in sizes] == [clock_view.TIME_FONT_SIZE] * 8 + [clock_view.DATE_FONT_SIZE] * 13, sizes
    (tx0, ty0, tx1, ty1), (dx0, dy0, dx1, dy1) = line_inks(screen)
    # no overlap, an even gap, inside the margins
    assert dy0 - ty1 >= 10, (weekday, ty1, dy0)
    assert tx0 >= SIDE_PANEL_WIDTH + CLOCK_MARGIN and tx1 <= W - CLOCK_MARGIN and ty0 >= CLOCK_MARGIN and dy1 <= H - CLOCK_MARGIN
    assert dx0 >= SIDE_PANEL_WIDTH + CLOCK_MARGIN and dx1 <= W - CLOCK_MARGIN
    # centered under the time and never wider than it
    assert abs((dx0 + dx1) - (tx0 + tx1)) <= 3, weekday
    assert tx0 <= dx0 and dx1 <= tx1, weekday
    widths[weekday] = (dx1 - dx0, tx1 - tx0, dy0 - ty1)
  # even the widest weekday stays slightly narrower; every day has the same gap
  assert max(w for w, _, _ in widths.values()) >= max(t for _, t, _ in widths.values()) - 14, widths
  assert len({g for _, _, g in widths.values()}) == 1, widths


def test_the_clock_draws_with_the_apps_inter_fonts_only(page, monkeypatch):
  # no font of its own (the Hangul subset is gone, kova_clockui_1203): the time in Inter Bold, the date in Inter Regular
  view, drive, frame, _, _, _, _ = page
  loads = []
  real_load = rl.load_font_ex
  monkeypatch.setattr(rl, "load_font_ex", lambda *args: loads.append(args) or real_load(*args))
  drawn = []
  real_draw = clock_view._draw_text
  monkeypatch.setattr(clock_view, "_draw_text", lambda font, text, *args: drawn.append((font.texture.id, text)) or real_draw(font, text, *args))
  shown = []
  for day in range(1, 8):  # 2026-12-01 (Tuesday) .. 12-07 (Monday)
    local = time.struct_time((2026, 12, day, 14, 5, 33, day % 7, 334 + day, 0))
    monkeypatch.setattr(view._clock_view, "_clock", LocalClock(localtime=lambda local=local: local, time_valid=lambda: True))
    frame()
    shown.append(view._clock_view.text[1])
  assert shown == ["2026.12.01 TUE", "2026.12.02 WED", "2026.12.03 THU", "2026.12.04 FRI", "2026.12.05 SAT", "2026.12.06 SUN",
                   "2026.12.07 MON"]
  assert loads == []
  inter = {gui_app.font(FontWeight.DISPLAY).texture.id, gui_app.font(FontWeight.ROMAN).texture.id}
  assert {font for font, _ in drawn} == inter
  assert all(text.isascii() for _, text in drawn)
  assert not hasattr(clock_view, "HANGUL_FONT_FILE")


def test_driving_mode_does_not_touch_the_clock(page):
  view, drive, frame, cameras, places, clocks, covered = page
  ui_state.screen_mode = SCREEN_MODE_DRIVING
  for _ in range(10):
    frame()
  drive.route = True
  for _ in range(10):
    frame()
  drive.route = False
  drive.alert = ALERTS["userPrompt"]
  for _ in range(10):
    frame()
  assert clocks == [] and places == [] and covered == []
  assert screen_mode.SCREEN_MODE_DRIVING == 0


def test_the_clock_moves_while_shown_after_the_interval(page):
  # ⑧ B: the real interval is 10 minutes (screen_mode tests); here 2 s of a fake clock, 20 frames a second
  view, drive, frame, cameras, _, _, _ = page
  now = [0.0]
  view._clock_view._monotonic = lambda: now[0]
  view._clock_view._place = ClockPlace(random.Random(9), Appearance(replace_interval=2.0))
  offsets = []
  for i in range(200):
    now[0] = i * 0.05
    screen = frame()
    offsets.append(view._clock_view.offset)
    x0, y0, x1, y1 = ink_box(screen)
    assert x0 >= SIDE_PANEL_WIDTH + CLOCK_MARGIN and x1 <= W - CLOCK_MARGIN and y0 >= CLOCK_MARGIN and y1 <= H - CLOCK_MARGIN
  moves = [i for i in range(1, len(offsets)) if offsets[i] != offsets[i - 1]]
  assert len(moves) == 4 and all(abs(i - 40 * (k + 1)) <= 1 for k, i in enumerate(moves))
  for i in moves:
    (ax, ay), (bx, by) = offsets[i - 1], offsets[i]
    assert (ax - bx) ** 2 + (ay - by) ** 2 >= REPLACE_MIN_MOVE ** 2
  assert recv_calls(cameras) == 0
