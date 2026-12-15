"""시계 모드 길 안내 화면(janpoo 12/03 17:08~17:10, kova_clockui_1203)을 창 없이 실제 위젯으로 그려 봄: 길 안내 중엔 시계 칸
전체(왼쪽 판 72 px을 뺀 칸)에 방향 화살표와 다음 안내까지 거리를 가장 크게, 도착 예정은 작은 줄로, GPS·경로·지도 프레임은 작은
아이콘(있음 초록·없음 회색, 길 안내 판 상태 글의 색). m·km·ft·mi 모든 거리와 가장 긴 도착 예정도 글자 픽셀이 제 칸 안, 아이콘 색
8가지, 안내 종류마다 길 안내 판(NavigationPanel)과 같은 화살표, 글자는 숫자·단위만, 경로 기다림은 큰 회색 경로 아이콘, 경고 동안
그리기 0번·카메라 recv 0, 길 안내가 끝나면 시계가 새로 뜸, 주행 모드는 오른쪽 길 안내 판 그대로.

The clock page's route view drawn headless with the real widgets: the arrow and the distance are the largest things in the
clock's area, the ETA a small line, GPS fix, route and map frames icons in the route panel's status colors; every distance in
m, km, ft and mi and the widest ETA draw inside their boxes; the icon colors for all eight states; the route panel's arrow
for every maneuver; numbers and units only; a large grey route icon while waiting; nothing under an alert and no camera
frame; the clock anew once guidance ends; Driving keeps its route panel.
"""
import itertools
import os
import random
import time

import numpy as np
import pytest

import raylib_nb as rl

from openpilot.cereal import log, messaging
from openpilot.kovapilot.display import screen_mode
from openpilot.kovapilot.display.screen_mode import CLOCK_MARGIN, SCREEN_MODE_CLOCK, SCREEN_MODE_DRIVING, ClockPlace, LocalClock
from openpilot.selfdrive.navigation.renderer import SIZE
from openpilot.selfdrive.ui.mici.onroad import SIDE_PANEL_WIDTH, clock_route_view
from openpilot.selfdrive.ui.mici.onroad.clock_route_view import (ARROW_BOX, ARROW_SCALE, ARROW_STROKE, DISTANCE_FONT_SIZE, ETA_FONT_SIZE,
                                                                 WAITING_ICON_SIZE, ClockRouteView, layout)
from openpilot.selfdrive.ui.mici.onroad.navigation import PANEL_WIDTH, NavigationPanel, eta_text, format_distance
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.lib.application import FONT_SCALE, gui_app

pytestmark = pytest.mark.skipif(os.environ.get("RAYLIB_BACKEND") != "headless", reason="draws with the headless raylib backend")

AlertSize = log.SelfdriveState.AlertSize
AlertStatus = log.SelfdriveState.AlertStatus
W, H = 536, 240
SCREEN = rl.Rectangle(0, 0, W, H)
AREA = rl.Rectangle(SIDE_PANEL_WIDTH, 0, W - SIDE_PANEL_WIDTH, H)  # the clock's area, right of the side panel
PANEL = rl.Rectangle(W - PANEL_WIDTH, 0, PANEL_WIDTH, H)  # where the driving page draws the route panel
INSIDE = (int(AREA.x) + CLOCK_MARGIN, CLOCK_MARGIN, W - CLOCK_MARGIN, H - CLOCK_MARGIN)  # x0, y0, x1, y1
MAX_METERS = 999_949.0  # "999.9 km", 621.3 mi: the longest the route panel's texts are checked for (kova_clockpush_1203)
ACCENT = (155, 230, 185)  # the route panel's colors for "yes" and "no" in its status lines
MUTED = (162, 175, 185)
MODIFIERS = ["", "straight", "left", "right", "slight left", "slight right", "sharp left", "sharp right", "uturn", "something new"]
# numbers, ".", the units m, km, ft, mi and min, and the ETA's " / "
TEXT_CHARS = set("0123456789. /kmftin")
ALERTS = {
  "userPrompt": ("take control", "steer now", AlertSize.mid, AlertStatus.userPrompt),
  "critical": ("TAKE CONTROL IMMEDIATELY", "steering unavailable", AlertSize.full, AlertStatus.critical),
  "normal": ("lane change", "", AlertSize.small, AlertStatus.normal),
}


@pytest.fixture(scope="module")
def app():
  if not rl.is_window_ready():
    gui_app.init_window("test_clock_route_view")
  rl.set_target_fps(0)
  yield gui_app.render()


@pytest.fixture(scope="module")
def sm():
  return messaging.SubMaster(list(ui_state.sm.services))


def _put(sm, name, msg):
  sm.data[name] = getattr(msg, name)
  sm.updated[name] = sm.seen[name] = sm.valid[name] = sm.alive[name] = True
  sm.recv_frame[name] = sm.frame
  sm.recv_time[name] = time.monotonic()
  sm.logMonoTime[name] = time.monotonic_ns()


def put_instruction(sm, modifier="left", maneuver=350.0, remaining=3_200.0, seconds=300.0):
  nav = messaging.new_message("navInstruction")
  nav.navInstruction.maneuverDistance = maneuver
  nav.navInstruction.maneuverModifier = modifier
  nav.navInstruction.distanceRemaining = remaining
  nav.navInstruction.timeRemaining = seconds
  _put(sm, "navInstruction", nav)


def screen_now():
  return np.flipud(rl.cpu.screen()[..., :3]).copy()


def ink(screen):
  """bounding box (x0, y0, x1, y1) of every non black pixel, or None"""
  ys, xs = np.nonzero(screen.max(axis=2))
  if len(xs) == 0:
    return None
  return int(xs.min()), int(ys.min()), int(xs.max()) + 1, int(ys.max()) + 1


def inside(box, rect) -> bool:
  x0, y0, x1, y1 = box
  return x0 >= rect.x and y0 >= rect.y and x1 <= rect.x + rect.width and y1 <= rect.y + rect.height


def crop(screen, rect):
  return screen[int(rect.y):int(rect.y + rect.height), int(rect.x):int(rect.x + rect.width)]


def count(pixels, color) -> int:
  return int((pixels.reshape(-1, 3) == color).all(axis=1).sum())


def outside(screen, rects) -> int:
  """non black pixels outside every rect"""
  mask = screen.max(axis=2) > 0
  for rect in rects:
    mask[int(rect.y):int(rect.y + rect.height), int(rect.x):int(rect.x + rect.width)] = False
  return int(mask.sum())


def every_distance(max_m: float = MAX_METERS) -> list[str]:
  """every text format_distance gives up to max_m (each 10 m, 50 ft, 0.1 km and 0.1 mi step is hit)"""
  texts, m = set(), 0.0
  while m <= max_m:
    texts.add(format_distance(m))
    m += 1.0 if m < 1000 else 50.0
  texts.add(format_distance(max_m))
  return sorted(texts)


class Route:
  """the route view alone in the clock's area, with what it reads: an instruction or none, a GPS fix or none, map frames"""

  def __init__(self, app, sm):
    self.app, self.sm = app, sm
    self.panel = NavigationPanel()
    self.view = ClockRouteView(self.panel)

  def instruction(self, **kwargs):
    put_instruction(self.sm, **kwargs)

  def no_route(self):
    self.sm.valid["navInstruction"] = self.sm.alive["navInstruction"] = False

  def gps(self, fix: bool):
    for name in ("gpsLocation", "gpsLocationExternal"):
      self.sm.valid[name] = False
    if fix:
      msg = messaging.new_message("gpsLocationExternal")
      msg.gpsLocationExternal.hasFix = True
      _put(self.sm, "gpsLocationExternal", msg)

  def map_frames(self, ready: bool):
    """as the panel's map client leaves it: a texture once connected, the time of the last frame with a timestamp"""
    if self.panel._texture is None:
      self.panel._texture = rl.load_texture_from_image(rl.Image(None, SIZE, SIZE, 1, rl.PixelFormat.PIXELFORMAT_UNCOMPRESSED_R8G8B8))
    self.panel._frame_time = rl.get_time() if ready else -100.0

  def draw(self, widget=None, rect=AREA):
    next(self.app)
    (widget or self.view).render(rect)
    return screen_now()

  def alone(self, draw):
    """one frame with only draw() on it"""
    next(self.app)
    draw()
    return screen_now()


@pytest.fixture
def route(app, sm, monkeypatch):
  monkeypatch.setattr(ui_state, "sm", sm)
  monkeypatch.setattr(ui_state, "is_metric", True)
  r = Route(app, sm)
  r.gps(False)
  r.no_route()
  yield r
  r.panel.close()


def test_the_layout_fills_the_clock_area_inside_its_margins():
  box = layout(AREA)
  parts = [box.arrow, box.distance, box.eta, *box.icons]
  x0, y0, x1, y1 = INSIDE
  for part in [*parts, box.waiting]:
    assert part.x >= x0 and part.y >= y0 and part.x + part.width <= x1 and part.y + part.height <= y1, part
  for a, b in itertools.combinations(parts, 2):
    assert a.x + a.width <= b.x or b.x + b.width <= a.x or a.y + a.height <= b.y or b.y + b.height <= a.y, (a, b)
  # the arrow and the distance take the area's width and most of its height, the ETA and the icons a row below them
  assert box.arrow.x == x0 and box.distance.x + box.distance.width == x1 and box.icons[2].x + box.icons[2].width == x1
  assert box.distance.height > 4 * box.eta.height and box.eta.y > box.distance.y + box.distance.height
  assert box.arrow.width == round(ARROW_BOX[2] * ARROW_SCALE) and box.arrow.height == round(ARROW_BOX[3] * ARROW_SCALE)


def test_the_arrow_and_the_distance_are_the_largest(app, route):
  route.gps(True)
  route.map_frames(True)
  route.instruction(maneuver=350.0, remaining=12_400.0, seconds=900.0)
  box = layout(AREA)
  heights = {}
  icon_drawers = (clock_route_view.draw_gps_icon, clock_route_view.draw_route_icon, clock_route_view.draw_map_icon)
  for name, paint in (("arrow", lambda: route.view._draw_arrow(box.arrow, "left", route.panel._accent)),
                      ("distance", lambda: route.view._draw_distance(box.distance, "350 m")),
                      ("eta", lambda: route.view._draw_eta(box.eta, "15 min / 12.4 km")),
                      ("icons", lambda: [icon_draw(icon, route.panel._accent) for icon, icon_draw in zip(box.icons, icon_drawers, strict=True)])):
    x0, y0, x1, y1 = ink(route.alone(paint))
    heights[name] = y1 - y0
  assert heights["arrow"] > 120 and heights["distance"] > 70, heights
  assert min(heights["arrow"], heights["distance"]) > 2 * max(heights["eta"], heights["icons"]), heights
  # and the whole view stays inside the area's margins
  assert inside(ink(route.draw()), rl.Rectangle(INSIDE[0], INSIDE[1], INSIDE[2] - INSIDE[0], INSIDE[3] - INSIDE[1]))


@pytest.mark.parametrize("metric", [True, False])
def test_every_distance_and_the_widest_eta_draw_inside_their_boxes(app, route, monkeypatch, metric):
  monkeypatch.setattr(ui_state, "is_metric", metric)
  view, box = route.view, layout(AREA)
  texts = every_distance()
  units = sorted({text.rsplit(" ", 1)[1] for text in texts})
  assert units == (["km", "m"] if metric else ["ft", "mi"])
  # under 100 km (100 mi) every distance fits at the full size; from there on (a fourth digit) it shrinks to fit, with one size
  # for all distances of the same shape. The digits sit in cells, so the widest shape of each unit decides.
  sizes: dict[str, set[int]] = {}
  for text in texts:
    size = view.distance_size(text, box.distance.width)
    number = text.rsplit(" ", 1)[0]
    assert (size < DISTANCE_FONT_SIZE) == ("." in number and len(number.split(".")[0]) >= 3), text
    assert view.distance_width(text, size) <= box.distance.width, text
    sizes.setdefault("".join("0" if ch.isdigit() else ch for ch in text), set()).add(size)
  assert all(len(s) == 1 for s in sizes.values()) and min(min(s) for s in sizes.values()) >= 85, sizes
  widest = {unit: max((t for t in texts if t.endswith(" " + unit)), key=lambda t: view.distance_width(t, DISTANCE_FONT_SIZE))
            for unit in units}
  assert widest.get("m", "1000 m") == "1000 m" and widest.get("ft", "1000 ft") == "1000 ft"
  assert view.distance_size("1000 m", box.distance.width) == view.distance_size("1000 ft", box.distance.width) == DISTANCE_FONT_SIZE
  for text in widest.values():
    shown = ink(route.alone(lambda text=text: view._draw_distance(box.distance, text)))
    assert inside(shown, box.distance), (text, shown)
  # the widest ETA (Inter adds glyph advances up, so the widest minutes and the widest distance make it) fits at the full size
  minutes = [f"{n} min / " for n in range(1, 1000)]
  widest_min = max(minutes, key=lambda t: view._text_width(t, ETA_FONT_SIZE))
  widest_eta = widest_min + max(texts, key=lambda t: view._text_width(t, ETA_FONT_SIZE))
  assert view._text_width(widest_eta, ETA_FONT_SIZE) == pytest.approx(
    rl.measure_text_ex(view._font, widest_eta, ETA_FONT_SIZE * FONT_SCALE, 0).x, abs=0.01)  # noqa: TID251
  assert view.eta_size(widest_eta, box.eta.width) == ETA_FONT_SIZE
  rng = random.Random(1203)
  assert all(view.eta_size(rng.choice(minutes) + rng.choice(texts), box.eta.width) == ETA_FONT_SIZE for _ in range(300))
  shown = ink(route.alone(lambda: view._draw_eta(box.eta, widest_eta)))
  assert inside(shown, box.eta), (widest_eta, shown)
  # drawn through the view from an instruction: the same ETA as the route panel, everything inside the margins
  route.gps(True)
  route.map_frames(True)
  route.instruction(maneuver=MAX_METERS if not metric else 995.0, remaining=MAX_METERS, seconds=999 * 60.0)
  screen = route.draw()
  assert inside(ink(screen), rl.Rectangle(INSIDE[0], INSIDE[1], INSIDE[2] - INSIDE[0], INSIDE[3] - INSIDE[1]))
  assert eta_text(route.sm["navInstruction"]) == f"999 min / {format_distance(MAX_METERS)}"


def test_beyond_the_checked_range_the_texts_shrink_to_stay_inside(app, route):
  view, box = route.view, layout(AREA)
  for text in ("1000.0 km", "99999.9 km", "12345.6 mi"):
    size = view.distance_size(text, box.distance.width)
    assert size < DISTANCE_FONT_SIZE and view.distance_width(text, size) <= box.distance.width, text
    assert inside(ink(route.alone(lambda text=text: view._draw_distance(box.distance, text))), box.distance), text
  eta = "99999 min / 99999.9 km"
  assert view.eta_size(eta, box.eta.width) < ETA_FONT_SIZE
  assert inside(ink(route.alone(lambda: view._draw_eta(box.eta, eta))), box.eta)


def test_the_icons_are_green_when_there_and_grey_when_not(app, route):
  panel = route.panel
  assert (panel._accent.r, panel._accent.g, panel._accent.b) == ACCENT and (panel._muted.r, panel._muted.g, panel._muted.b) == MUTED
  icons = layout(AREA).icons
  box = layout(AREA)
  shapes: dict[int, set[bytes]] = {}
  for gps_ok, route_ok, map_ok in itertools.product((False, True), repeat=3):
    route.gps(gps_ok)
    if route_ok:
      route.instruction()
    else:
      route.no_route()
    route.map_frames(map_ok)
    screen = route.draw()
    assert route.view.statuses() == (gps_ok, route_ok, map_ok)
    # everything drawn stays in its own box: arrow, distance, ETA and icons, or the large icon while waiting
    assert outside(screen, [box.arrow, box.distance, box.eta, *box.icons, box.waiting]) == 0
    for i, (icon, ok) in enumerate(zip(icons, (gps_ok, route_ok, map_ok), strict=True)):
      part = crop(screen, icon)
      want, other = (ACCENT, MUTED) if ok else (MUTED, ACCENT)
      state = (i, gps_ok, route_ok, map_ok)
      assert count(part, want) > 40 and count(part, other) == 0, state
      shapes.setdefault(i, set()).add((part.max(axis=2) > 0).tobytes())
  # each icon keeps its shape in both colors, and the three differ
  assert all(len(s) == 1 for s in shapes.values())
  assert len({next(iter(s)) for s in shapes.values()}) == 3


def _grid(line, origin, scale):
  ax, ay, bx, by, _ = line
  return tuple(round(v, 3) for v in ((ax - origin[0]) / scale, (ay - origin[1]) / scale, (bx - origin[0]) / scale, (by - origin[1]) / scale))


def test_every_maneuver_gets_the_route_panels_arrow(app, route, monkeypatch):
  lines = []
  real_line = rl.draw_line_ex
  monkeypatch.setattr(rl, "draw_line_ex", lambda a, b, width, color: lines.append((a.x, a.y, b.x, b.y, width)) or real_line(a, b, width, color))
  box = layout(AREA).arrow
  origin = (box.x - ARROW_BOX[0] * ARROW_SCALE, box.y - ARROW_BOX[1] * ARROW_SCALE)
  stroke = ARROW_STROKE * ARROW_SCALE
  kinds = {}
  for modifier in MODIFIERS:
    route.instruction(modifier=modifier)
    lines.clear()
    route.draw(route.panel, PANEL)
    want = [_grid(line, (PANEL.x + 31, PANEL.y + 30), 1.4) for line in lines if line[4] == 7]
    lines.clear()
    route.draw()
    got = [_grid(line, origin, ARROW_SCALE) for line in lines if line[4] == stroke]
    assert len(want) >= 4 and got == want, modifier
    kinds[modifier] = tuple(got)
  # three arrows: straight for no modifier and 'straight', a left turn for every 'left', a right turn for the rest
  assert kinds[""] == kinds["straight"]
  assert kinds["left"] == kinds["slight left"] == kinds["sharp left"]
  assert kinds["right"] == kinds["slight right"] == kinds["sharp right"] == kinds["uturn"] == kinds["something new"]
  assert len({kinds[""], kinds["left"], kinds["right"]}) == 3
  assert kinds["left"] == tuple((-ax, ay, -bx, by) for ax, ay, bx, by in kinds["right"])  # mirror images
  # the arrow's ink stays in its box
  route.instruction(modifier="sharp left")
  assert inside(ink(route.alone(lambda: route.view._draw_arrow(box, "sharp left", route.panel._accent))), box)
  assert inside(ink(route.alone(lambda: route.view._draw_arrow(box, "", route.panel._accent))), box)


def test_text_is_numbers_and_units_only(app, route, monkeypatch):
  texts = []
  real_draw = rl._orig_draw_text_ex
  monkeypatch.setattr(rl, "_orig_draw_text_ex", lambda font, text, *args: texts.append(text) or real_draw(font, text, *args))
  for metric, maneuver in itertools.product((True, False), (40.0, 350.0, 995.0, 1_200.0, 12_400.0, 400_000.0)):
    ui_state.is_metric = metric
    route.gps(metric)
    route.map_frames(not metric)
    route.instruction(maneuver=maneuver, remaining=maneuver * 3, seconds=maneuver / 10)
    route.draw()
  ui_state.is_metric = True
  shown = "".join(texts)
  assert len(texts) > 12 and set(shown) <= TEXT_CHARS, set(shown) - TEXT_CHARS
  for word in ("Waiting", "GPS", "Route", "Map", "yes", "no"):
    assert word not in shown
  # waiting for a route: no text at all
  texts.clear()
  route.no_route()
  route.draw()
  assert texts == []


def test_waiting_for_a_route_shows_a_large_grey_route_icon(app, route, monkeypatch):
  icons = []
  real_route_icon = clock_route_view.draw_route_icon
  monkeypatch.setattr(clock_route_view, "draw_route_icon", lambda box, color: icons.append((box.width, color.g)) or real_route_icon(box, color))
  route.no_route()
  route.gps(True)
  route.map_frames(True)
  screen = route.draw()
  box = layout(AREA)
  assert icons == [(WAITING_ICON_SIZE, MUTED[1]), (box.icons[1].width, MUTED[1])]  # the large one and the small one, grey
  big = crop(screen, box.waiting)
  assert count(big, MUTED) > 1500 and count(big, ACCENT) == 0
  assert inside(ink(big), rl.Rectangle(0, 0, box.waiting.width, box.waiting.height))
  # no arrow and no distance: above the bottom row there is only the large icon, in the middle of the area
  above = screen[:int(box.eta.y)]
  x0, y0, x1, y1 = ink(above)
  assert inside((x0, y0, x1, y1), box.waiting)
  assert abs((x0 + x1) / 2 - (AREA.x + AREA.width / 2)) <= 2


# --- on the onroad page ----------------------------------------------------------------------------------------------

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
      put_instruction(sm, maneuver=350.0, remaining=12_400.0, seconds=900.0)
    else:
      sm.valid["navInstruction"] = sm.alive["navInstruction"] = False
    ui_state.navigation_enabled = ui_state.nav_destination_set = self.route
    sm.frame += 1


@pytest.fixture
def page(app, sm, monkeypatch):
  from openpilot.selfdrive.ui.mici.onroad.augmented_road_view import AugmentedRoadView
  sm.frame = 1
  monkeypatch.setattr(ui_state, "sm", sm)
  monkeypatch.setattr(ui_state, "is_metric", True)
  monkeypatch.setattr(ui_state, "started", True)
  monkeypatch.setattr(ui_state, "ignition", True)
  monkeypatch.setattr(ui_state, "started_time", time.monotonic())
  monkeypatch.setattr(ui_state, "_started_frame", 0)
  monkeypatch.setattr(ui_state, "screen_mode", SCREEN_MODE_CLOCK)
  monkeypatch.setattr(ui_state, "navigation_enabled", False)
  monkeypatch.setattr(ui_state, "nav_destination_set", False)
  for name in ("gpsLocation", "gpsLocationExternal"):
    sm.valid[name] = False
  views, calls = [], {"clock": [], "route": [], "panel": [], "places": []}
  real_place = screen_mode.place_block

  def place(*args, **kwargs):
    calls["places"].append(gui_app.frame)
    return real_place(*args, **kwargs)

  monkeypatch.setattr(screen_mode, "place_block", place)

  def new_view(record=True):
    view = AugmentedRoadView()
    view.set_rect(SCREEN)
    cameras = {stream: CountingClient() for stream in view._clients}
    view._clients = cameras
    view.client = cameras[view.stream_type]
    view._clock_view._place = ClockPlace(random.Random(1203))
    view._clock_view._clock = LocalClock(localtime=lambda: time.struct_time((2026, 12, 3, 17, 30, 8, 3, 337, 0)), time_valid=lambda: True)
    views.append(view)
    if record:
      for name, widget in (("clock", view._clock_view), ("route", view._clock_route_view), ("panel", view._navigation)):
        real = widget.render

        def render(rect=None, real=real, name=name):
          calls[name].append(gui_app.frame)
          return real(rect)

        monkeypatch.setattr(widget, "render", render)
    return view, cameras

  view, cameras = new_view()
  drive = Drive(sm)

  def frame(target=None):
    next(app)
    drive.feed()
    (target or view).render(SCREEN)
    return screen_now()

  frame.new_view = new_view
  yield view, drive, frame, cameras, calls
  for other in views:
    other.close()


def recv_calls(cameras):
  return sum(c.recv_calls for c in cameras.values())


@pytest.mark.parametrize("kind", sorted(ALERTS))
def test_an_alert_hides_the_route_view_and_the_clock_comes_back_anew_after_guidance(page, monkeypatch, kind):
  view, drive, frame, cameras, calls = page
  for _ in range(5):
    frame()
  assert len(calls["clock"]) == 5 and len(calls["places"]) == 1
  drive.route = True
  for _ in range(20):
    quiet = frame()
  assert len(calls["route"]) == 20 and len(calls["clock"]) == 5  # the route view in the clock's place
  assert ink(quiet[:, SIDE_PANEL_WIDTH:]) is not None
  drive.alert = ALERTS[kind]
  shown, alert_frames = [], []
  for _ in range(30):
    shown.append(frame())
    alert_frames.append(gui_app.frame)
  drive.alert = None
  fading = []
  while view._alert_renderer._prev_alert is not None:  # the alert fading out
    fading.append(frame())
    alert_frames.append(gui_app.frame)
    assert len(fading) < 100
  after = frame()
  assert len(fading) >= 3 and fading[0][:, SIDE_PANEL_WIDTH:].max() > 0
  assert not set(calls["route"]) & set(alert_frames) and not set(calls["clock"]) & set(alert_frames)  # not drawn under the alert
  assert calls["route"][-1] == gui_app.frame  # back right after it, as it was
  assert np.array_equal(quiet[:, SIDE_PANEL_WIDTH:], after[:, SIDE_PANEL_WIDTH:])
  # pixel for pixel the alert alone: a second page whose clock and route view never draw, fed the same frames (the alert's
  # slide and fade filters count frames, so the same number before the alert)
  ref, _ = frame.new_view(record=False)
  monkeypatch.setattr(ref._clock_view, "_render", lambda rect: None)
  monkeypatch.setattr(ref._clock_route_view, "_render", lambda rect: None)
  drive.route = False
  for _ in range(5):
    frame(target=ref)
  drive.route = True
  for _ in range(20):
    frame(target=ref)
  drive.alert = ALERTS[kind]
  ref_shown = [frame(target=ref) for _ in range(30)]
  drive.alert = None
  ref_fading = [frame(target=ref) for _ in range(len(fading))]
  for got, want in zip(shown + fading, ref_shown + ref_fading, strict=True):
    assert np.array_equal(got[:, SIDE_PANEL_WIDTH:], want[:, SIDE_PANEL_WIDTH:])
  assert ref_shown[-1][:, SIDE_PANEL_WIDTH:].max() > 0  # the reference does draw the alert
  # guidance ends: the clock appears anew in a new place
  drive.route = False
  places = len(calls["places"])
  frame()
  frame(target=view)
  assert len(calls["places"]) == places + 1 and calls["clock"][-1] == gui_app.frame
  assert calls["panel"] == [] and recv_calls(cameras) == 0  # never the route panel, never a camera frame


def test_driving_keeps_its_route_panel_at_the_right_edge(page):
  view, drive, frame, cameras, calls = page
  ui_state.screen_mode = SCREEN_MODE_DRIVING
  drive.route = True
  for _ in range(10):
    screen = frame()
  assert len(calls["panel"]) == 10 and calls["route"] == [] and calls["clock"] == []
  assert view._navigation.rect.x == W - PANEL_WIDTH and view._navigation.rect.width == PANEL_WIDTH
  assert (crop(screen, PANEL).reshape(-1, 3) == (7, 13, 18)).all(axis=1).mean() > 0.3  # the panel's own background
  assert recv_calls(cameras) == 10  # and the camera, as before
