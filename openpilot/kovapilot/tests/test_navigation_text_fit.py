"""길 안내 판 글이 칸보다 길면 글자를 줄여 칸 안에 맞춤(janpoo 12/03 15:55 ② A, kova_clockpush_1203): 도착 예정 줄
(`15 min / 12.4 km`)은 칸(판 폭-18 = 243 px)에 들어가는 가장 큰 크기로 줄고(34 → 24까지, 줄의 가운데 유지), 잘리거나 흐려지지
않고 모두 그려짐. 칸에 들어가는 글은 크기·픽셀 그대로. 남은 거리·'Waiting for route'·상태 줄은 가장 긴 경우도 칸 안이라 그대로.
주행 화면의 길 안내 판(오른쪽 끝 261 px). 시계 화면은 kova_clockui_1203부터 이 판 대신 시계 칸 전체에 자기 길 안내 화면을 그림.

The route panel drawn headless: a long ETA line takes the largest font that fits its 243 px line (34 down to 24, keeping the
line's middle) and draws whole, not cut or faded; a fitting one keeps 34 and its pixels. The other texts fit at their sizes
for the longest values (measured here) and are unchanged. The driving page draws this panel; the clock page draws its own
route view in the clock's area instead (kova_clockui_1203).
"""
import os
import random
import time

import numpy as np
import pytest

import raylib_nb as rl

from openpilot.cereal import messaging
from openpilot.selfdrive.ui.mici.onroad import navigation
from openpilot.selfdrive.ui.mici.onroad.navigation import (ETA_FONT_SIZE, ETA_MIN_FONT_SIZE, PANEL_WIDTH, NavigationPanel, fit_font_size,
                                                           format_distance)
from openpilot.selfdrive.ui.ui_state import ui_state
from openpilot.system.ui.lib.application import FONT_SCALE, FontWeight, gui_app
from openpilot.system.ui.lib.multilang import multilang
from openpilot.system.ui.lib.text_measure import measure_text_cached

pytestmark = pytest.mark.skipif(os.environ.get("RAYLIB_BACKEND") != "headless", reason="draws with the headless raylib backend")

W, H = 536, 240
PANEL = rl.Rectangle(W - PANEL_WIDTH, 0, PANEL_WIDTH, H)  # where the driving page draws it, at the right edge
PX = int(PANEL.x)
BG = np.array((7, 13, 18))
ETA_X, ETA_W = PX + 9, PANEL_WIDTH - 18  # navigation.py: rl.Rectangle(x+9, y+rect.height-45, rect.width-18, 40)
ETA_Y = H - 45
BAND = slice(H - 50, H)  # below the map: only the panel's background and the ETA line
MAX_METERS = 999_949.0  # "999.9 km", 621.3 mi

# (minutes, meters): wider than the line at 34 in Inter (most of them in both units) and short ones that fit
LONG = [(15, 12_400.0), (59, 99_000.0), (100, 100_000.0), (400, 400_000.0), (444, 444_444.0), (999, MAX_METERS), (999, 995.0),
        (888, 888_800.0)]
SHORT = [(1, 50.0), (9, 950.0), (5, 3_200.0), (12, 900.0)]


def eta_text(minutes: int, meters: float) -> str:
  return f'{minutes} min / {format_distance(meters)}'


def every_distance(max_m: float = MAX_METERS) -> list[str]:
  """every text format_distance gives up to max_m (each 10 m, 50 ft, 0.1 km and 0.1 mi step is hit)"""
  texts, m = set(), 0.0
  while m <= max_m:
    texts.add(format_distance(m))
    m += 1.0 if m < 1000 else 50.0
  texts.add(format_distance(max_m))
  return sorted(texts)


@pytest.fixture(scope="module")
def app():
  if not rl.is_window_ready():
    gui_app.init_window("test_navigation_text_fit")
  rl.set_target_fps(0)
  yield gui_app.render()


@pytest.fixture(scope="module")
def sm():
  return messaging.SubMaster(list(ui_state.sm.services))


@pytest.fixture
def panel(app, sm, monkeypatch):
  monkeypatch.setattr(ui_state, "sm", sm)
  monkeypatch.setattr(ui_state, "is_metric", True)
  widgets = [NavigationPanel()]

  def route(minutes: int | None, meters: float = 0.0, maneuver: float = 350.0):
    if minutes is None:
      sm.valid["navInstruction"] = sm.alive["navInstruction"] = False
      return
    nav = messaging.new_message("navInstruction")
    nav.navInstruction.maneuverDistance = maneuver
    nav.navInstruction.maneuverModifier = "left"
    nav.navInstruction.distanceRemaining = meters
    nav.navInstruction.timeRemaining = minutes * 60.0
    sm.data["navInstruction"] = nav.navInstruction
    sm.valid["navInstruction"] = sm.alive["navInstruction"] = sm.updated["navInstruction"] = True
    sm.recv_time["navInstruction"] = time.monotonic()

  def draw(target=None):
    next(app)
    (target or widgets[0]).render(PANEL)
    return np.flipud(rl.cpu.screen()[..., :3]).copy()

  def another():
    widgets.append(NavigationPanel())
    return widgets[-1]

  draw.another = another
  yield widgets[0], route, draw
  for widget in widgets:
    widget.close()


def ink(screen, rows=BAND):
  """columns and rows of every pixel in rows of the panel that isn't the panel's background"""
  ys, xs = np.nonzero((screen[rows, PX:W] != BG).any(axis=2))
  return xs + PX, ys + (rows.start or 0)


def free_eta(app, text: str, size: int) -> np.ndarray:
  """the ETA line drawn freely (no label, no box) on the panel's background where the panel puts it"""
  next(app)
  rl.draw_rectangle(PX, BAND.start, PANEL_WIDTH, H - BAND.start, rl.Color(*map(int, BG), 255))
  shift = round((ETA_FONT_SIZE - size) * FONT_SCALE / 2)
  rl.draw_text_ex(gui_app.font(FontWeight.BOLD), text, rl.Vector2(ETA_X, ETA_Y + shift), size, 0, rl.WHITE)
  return np.flipud(rl.cpu.screen()[..., :3]).copy()


@pytest.mark.parametrize("metric", [True, False])
def test_a_long_eta_shrinks_to_fit_its_line_and_draws_whole(app, panel, monkeypatch, metric):
  widget, route, draw = panel
  monkeypatch.setattr(ui_state, "is_metric", metric)
  font = gui_app.font(FontWeight.BOLD)
  sizes = {}
  for minutes, meters in LONG:
    text = eta_text(minutes, meters)
    size = sizes[text] = fit_font_size(font, text, ETA_W, ETA_FONT_SIZE, ETA_MIN_FONT_SIZE)
    # the largest size that fits, never below the minimum
    assert ETA_MIN_FONT_SIZE <= size <= ETA_FONT_SIZE
    assert measure_text_cached(font, text, size).x <= ETA_W, text
    assert size == ETA_FONT_SIZE or measure_text_cached(font, text, size + 1).x > ETA_W, text
    route(minutes, meters)
    screen = draw()
    assert widget._eta_label.text == text and widget._eta_label.font_size == size
    assert not widget._eta_label._needs_scroll  # no cut, no fade, no scrolling
    xs, ys = ink(screen)
    assert len(xs) and xs.min() >= ETA_X and xs.max() < ETA_X + ETA_W and ys.min() >= ETA_Y, text  # every glyph pixel in the line
    assert np.array_equal(screen[BAND, PX:W], free_eta(app, text, size)[BAND, PX:W]), text  # and the whole text
  assert sum(size < ETA_FONT_SIZE for size in sizes.values()) >= 3
  if metric:
    assert sizes["15 min / 12.4 km"] < ETA_FONT_SIZE  # the line janpoo saw cut


@pytest.mark.parametrize("metric", [True, False])
def test_a_fitting_eta_keeps_its_size_and_pixels(app, panel, monkeypatch, metric):
  widget, route, draw = panel
  monkeypatch.setattr(ui_state, "is_metric", metric)
  font = gui_app.font(FontWeight.BOLD)
  plain = draw.another()
  for minutes, meters in SHORT:
    text = eta_text(minutes, meters)
    assert measure_text_cached(font, text, ETA_FONT_SIZE).x <= ETA_W, text
    route(minutes, meters)
    screen = draw()
    assert widget._eta_label.font_size == ETA_FONT_SIZE, text
    # as without shrinking (the minimum at the full size), pixel for pixel
    monkeypatch.setattr(navigation, "ETA_MIN_FONT_SIZE", ETA_FONT_SIZE)
    unshrunk = draw(plain)
    monkeypatch.setattr(navigation, "ETA_MIN_FONT_SIZE", ETA_MIN_FONT_SIZE)
    assert np.array_equal(screen[:, PX:W], unshrunk[:, PX:W]), text


def test_beyond_the_minimum_it_scrolls_at_the_minimum_as_before(app, panel):
  widget, route, draw = panel
  route(99_999, 99_999_949.0)  # "99999 min / 99999.9 km": far outside what the panel is asked to show
  draw()
  assert widget._eta_label.font_size == ETA_MIN_FONT_SIZE and widget._eta_label._needs_scroll


@pytest.mark.parametrize("language", ["en", "ko"])
def test_the_longest_texts_fit_at_their_sizes(app, monkeypatch, language):
  # measured like the labels measure them, with the UI language's font (Inter, or the Noto fallback for Korean)
  monkeypatch.setattr(multilang, "_language", language)
  if multilang.requires_font_fallback():
    gui_app.fallback_font()
  bold, medium = gui_app.font(FontWeight.BOLD), gui_app.font(FontWeight.MEDIUM)
  rng = random.Random(1203)
  minutes = [f'{n} min / ' for n in range(1, 1000)]
  widest_min = max(minutes, key=lambda t: measure_text_cached(bold, t, ETA_FONT_SIZE).x)
  for metric in (True, False):
    monkeypatch.setattr(ui_state, "is_metric", metric)
    distances = every_distance()
    if not metric:
      assert {"1000 ft", "0.2 mi", "621.3 mi"} <= set(distances)
    widest = max(distances, key=lambda t: measure_text_cached(bold, t, ETA_FONT_SIZE).x)
    worst = widest_min + widest
    # glyph advances add up (raylib has no kerning), so the widest minutes and the widest distance make the widest ETA
    assert measure_text_cached(bold, worst, ETA_FONT_SIZE).x == pytest.approx(
      measure_text_cached(bold, widest_min, ETA_FONT_SIZE).x + measure_text_cached(bold, widest, ETA_FONT_SIZE).x, abs=0.01)
    # every ETA up to 999 min and 999.9 km (621.3 mi) fits its line after shrinking, never below the minimum
    for text in [worst] + [rng.choice(minutes) + rng.choice(distances) for _ in range(300)]:
      size = fit_font_size(bold, text, ETA_W, ETA_FONT_SIZE, ETA_MIN_FONT_SIZE)
      assert measure_text_cached(bold, text, size).x <= ETA_W, text
    # the distance to the turn (34, rect.width-72) and 'Waiting for route' (26, rect.width-24) fit unchanged
    assert measure_text_cached(bold, widest, 34).x <= PANEL_WIDTH - 72
    assert measure_text_cached(bold, 'Waiting for route', 26).x <= PANEL_WIDTH - 24
  # the status lines (22, map width-20)
  for name in ('GPS fix', 'Route', 'Map frames'):
    for value in ('yes', 'no'):
      assert measure_text_cached(medium, f'{name}: {value}', 22).x <= PANEL_WIDTH - 16 - 20


def test_the_other_texts_draw_inside_their_boxes(app, panel, monkeypatch):
  widget, route, draw = panel
  # waiting for a route: the title, and the three status lines in place of the map
  route(None)
  screen = draw()
  xs, _ = ink(screen, slice(0, 61))
  assert len(xs) and xs.min() >= PX + 12 and xs.max() < PX + 12 + PANEL_WIDTH - 24
  status = screen[61:H - 50, PX:W]
  ys, xs = np.nonzero((status != 0).any(axis=2) & (status != BG).any(axis=2))
  assert len(xs) and xs.min() >= 8 + 10 and xs.max() < 8 + 10 + PANEL_WIDTH - 16 - 20
  # routing with the widest distance to the turn: it stays right of the arrow, inside its box
  for metric, meters in ((True, 400_000.0), (False, 643_738.0)):
    monkeypatch.setattr(ui_state, "is_metric", metric)
    route(15, 12_400.0, maneuver=meters)
    screen = draw()
    ys, xs = np.nonzero((screen[11:51, PX + 64:W] != BG).any(axis=2))
    assert len(xs) and xs.max() < PANEL_WIDTH - 72, format_distance(meters)
