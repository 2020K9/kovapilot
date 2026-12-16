"""KOVA kova_limithudfix_1211 (janpoo 12/11 12:24:48 '다 좋은데 검은 배경없이 보여주는게 깔끔하지 않을까? 어떻게 생각해? 어짜피 배경이
검정색이야. 그리고 시계화면일때도 나오는거지?', 12:33:49 '시계화면에서는 시계 위에 그려도 시계 대신에 제한속도 있을 때나 크루즈 속도 변경시에는
원래 위치에 보여도 괜찮어', 12:34:29 '굳이 새로 만들지 않고 같이 속도 표시 코드를 같이 써도 된다는 뜻이야', 12:52:45 '제한 속도가 보일 때
크루즈 속도도 같이 표시해줘'): the comma four limit display without its black box, the set speed with it, and on the clock page too.
- driving page: no box, the set speed's drop shadow behind; the number, the reason and their place as before (kova_limithudimpl_1211);
  the set speed (MAX) shown while the limit display shows, its 2 s tail included, past 2.5 s after a change; then it fades out;
- clock page (display.onroad_screen_mode 1): the driving page's own top left drawing at its place and size — the limit display while
  the plan shows it (its 2 s tail included) and the set speed, frame for frame as the driving page; the clock hides only while its
  ink overlaps theirs and comes back in the same place, both show when they don't; nothing under an alert;
- route guidance on the clock page: arrow, distance, ETA and icons all drawn below the display, no overlap;
- without the display the clock page calls exactly what it called before; no limit display without openpilot longitudinal or dashcam.
Drawn headless with the real widgets, as test_clock_view.
KOVA: 콤마 four 제한 표시 검은 상자 없음(그림자만, 숫자·까닭·자리 그대로) · 제한 동안 설정 속도도(2.5초 넘어도, 끝+2초 뒤 사라짐) ·
시계 화면 = 운전 화면 그리기 그대로(같은 자리·때) · 겹칠 때만 시계 숨김(같은 자리로 돌아옴)·안 겹치면 둘 다 · 알림 동안 0 · 길 안내는
그 밑, 겹침 0 · 표시 없음 = 지금 부름 그대로 · 콤마 종방향 끔·대시캠 = 0.
"""
import os
import random
import time
from types import SimpleNamespace

import numpy as np
import pytest

import raylib_nb as rl

from openpilot.cereal import messaging
from openpilot.kovapilot.display import limit_hud, screen_mode
from openpilot.kovapilot.display.screen_mode import SCREEN_MODE_CLOCK, SCREEN_MODE_DRIVING, ClockPlace, LocalClock
from openpilot.kovapilot.longitudinal import limit_display as ld
from openpilot.kovapilot.tests.test_clock_view import ALERTS, FIXED, CountingClient, _put, app, sm  # noqa: F401 (the fixtures)
from openpilot.kovapilot.tests.test_limit_display_1211 import CAMERA, cp_of, shown
from openpilot.selfdrive.ui.mici.onroad import SIDE_PANEL_WIDTH, clock_route_view, clock_view
from openpilot.selfdrive.ui.ui_state import UIStatus, ui_state
from openpilot.system.ui.lib.application import gui_app

pytestmark = pytest.mark.skipif(os.environ.get("RAYLIB_BACKEND") != "headless", reason="draws with the headless raylib backend")

W, H = 536, 240
RECT = rl.Rectangle(0, 0, W, H)
CONTENT = rl.Rectangle(SIDE_PANEL_WIDTH, 0, W - SIDE_PANEL_WIDTH, H)
DT = 0.05  # s per frame of the fake clock (20 fps)


class Feed:
  """the messages each frame: engaged at set_kph, the plan's limit display (kph, reason), an alert or none, route guidance or none"""
  def __init__(self, submaster):
    self.sm, self.set_kph, self.limit, self.alert, self.route = submaster, 100.0, (0, ld.NONE), None, False

  def __call__(self):
    msgs = self.sm
    for name in msgs.updated:
      msgs.updated[name] = False
    ss = messaging.new_message("selfdriveState")
    ss.selfdriveState.enabled, ss.selfdriveState.state = True, "enabled"
    if self.alert is not None:
      text1, text2, size, status = self.alert
      ss.selfdriveState.alertText1, ss.selfdriveState.alertText2 = text1, text2
      ss.selfdriveState.alertSize, ss.selfdriveState.alertStatus = size, status
      ss.selfdriveState.alertType = "testAlert/warning"
    _put(msgs, "selfdriveState", ss)
    cs = messaging.new_message("carState")
    cs.carState.vEgo, cs.carState.vCruiseCluster, cs.carState.vCruise = 20.0, self.set_kph, self.set_kph
    _put(msgs, "carState", cs)
    lp = messaging.new_message("longitudinalPlan")
    _put(msgs, "longitudinalPlan", lp)
    klp = messaging.new_message("kovaLongitudinalPlan")  # kova_up10_1215 5부 B: the limit display's two fields are there
    klp.kovaLongitudinalPlan.kovaLimitTargetKph, klp.kovaLongitudinalPlan.kovaLimitReason = self.limit
    _put(msgs, "kovaLongitudinalPlan", klp)
    if self.route:
      nav = messaging.new_message("navInstruction")
      nav.navInstruction.maneuverDistance, nav.navInstruction.maneuverModifier = 350.0, "left"
      nav.navInstruction.distanceRemaining, nav.navInstruction.timeRemaining = 3_200.0, 300.0
      _put(msgs, "navInstruction", nav)
    else:
      msgs.valid["navInstruction"] = msgs.alive["navInstruction"] = False
    ui_state.navigation_enabled = ui_state.nav_destination_set = self.route
    msgs.frame += 1


@pytest.fixture
def page(app, sm, monkeypatch):  # noqa: F811
  from openpilot.selfdrive.ui.mici.onroad.augmented_road_view import AugmentedRoadView
  sm.frame = 1
  for name, value in (("sm", sm), ("started", True), ("ignition", True), ("started_time", time.monotonic()), ("_started_frame", 0),
                      ("screen_mode", SCREEN_MODE_CLOCK), ("navigation_enabled", False), ("nav_destination_set", False),
                      ("is_metric", True), ("status", UIStatus.ENGAGED)):
    monkeypatch.setattr(ui_state, name, value)
  for name in ("gpsLocation", "gpsLocationExternal"):
    sm.valid[name] = False
  now = [1000.0]
  monkeypatch.setattr(rl, "get_time", lambda: now[0])
  offsets = []  # the clock's place each time it is placed anew (place_block), None: random as before
  real_place = screen_mode.place_block
  monkeypatch.setattr(screen_mode, "place_block", lambda *a, **k: offsets.pop(0) if offsets else real_place(*a, **k))

  def new_view():
    view = AugmentedRoadView()
    view.set_rect(RECT)
    view._clients = {stream: CountingClient() for stream in view._clients}
    view.client = view._clients[view.stream_type]
    view._clock_view._place = ClockPlace(random.Random(1211))
    view._clock_view._clock = LocalClock(localtime=lambda: FIXED, time_valid=lambda: True)
    return view

  view, feed, calls = new_view(), Feed(sm), []
  for widget, name in ((view._clock_view, "render"), (view._clock_view, "hide_under_alert"), (view._clock_view, "render_clear_of"),
                       (view._clock_route_view, "render")):
    real = getattr(widget, name)
    monkeypatch.setattr(widget, name, lambda *a, real=real, name=name, widget=widget: calls.append((type(widget).__name__, name, a)) or real(*a))
  glyphs = []
  real_text = clock_view._draw_text
  monkeypatch.setattr(clock_view, "_draw_text", lambda *a: glyphs.append(gui_app.frame) or real_text(*a))

  def frame(target=None):
    """one frame of the page (or target), the screen top row first"""
    next(app)
    now[0] += DT
    feed()
    (target or view).render(RECT)
    return np.flipud(rl.cpu.screen()[..., :3]).copy()

  yield SimpleNamespace(view=view, feed=feed, frame=frame, calls=calls, glyphs=glyphs, offsets=offsets, new_view=new_view, now=now)
  view.close()


def yellow(screen) -> int:
  """pixels of the limit number (NUMBER_COLOR 255, 200, 0) right of the side panel"""
  area = screen[:, SIDE_PANEL_WIDTH:].astype(int)
  return int(((area[..., 0] > 200) & (area[..., 1] > 140) & (area[..., 1] < 230) & (area[..., 2] < 80)).sum())


def overlap(a: rl.Rectangle, b: rl.Rectangle) -> bool:
  return a.x < b.x + b.width and b.x < a.x + a.width and a.y < b.y + b.height and b.y < a.y + a.height


# ---- the driving page ---------------------------------------------------------------------------------------------------------
def test_driving_page_no_box_the_set_speed_shadow_same_words_and_place(monkeypatch):
  calls = []
  record = lambda name: lambda *a: calls.append((name, a))  # noqa: E731
  for name in ("draw_text_ex", "draw_rectangle_rounded", "draw_rectangle_rounded_lines_ex", "draw_circle_gradient"):
    monkeypatch.setattr(limit_hud.rl, name, record(name))
  monkeypatch.setattr(limit_hud, "measure_text_cached", lambda font, text, size: SimpleNamespace(x=len(text) * size / 2))
  monkeypatch.setattr(limit_hud.gui_app, "font", lambda weight=None: None)
  plan = messaging.new_message("kovaLongitudinalPlan").kovaLongitudinalPlan  # kova_up10_1215 5부 B: kovaLongitudinalPlan
  plan.kovaLimitTargetKph, plan.kovaLimitReason = 30, ld.CAMERA
  state = SimpleNamespace(started=True, is_metric=True, received_since_started=lambda name: True,
                          sm={"kovaLongitudinalPlan": plan, "carState": messaging.new_message("carState").carState})
  state.sm["carState"].vCruiseCluster = 100.0
  boxes = limit_hud.LimitHud().draw_mici(rl.Rectangle(72, 0, 464, 240), state)
  x, y = 72 + 17 + 3 * 112 / 2 + 8, 6  # right of the set speed "100" (x 17, size 112), as kova_limithudimpl_1211
  assert [name for name, _ in calls] == ["draw_circle_gradient", "draw_text_ex", "draw_text_ex"]  # no box
  center, radius, inner, outer = calls[0][1]
  assert (center.x, center.y, radius) == (x + 68, y + 56, 81) and (inner.r, inner.g, inner.b, inner.a) == (0, 0, 0, 127) and outer.a == 0
  (_, number, at_n, size_n, _, color_n), (_, reason, at_r, size_r, _, _) = (args for _, args in calls[1:])
  assert (number, at_n.x, at_n.y, size_n) == ("30", x + (136 - 64) / 2, y, 64) and (color_n.r, color_n.g, color_n.b) == (255, 200, 0)
  assert (reason, at_r.x, at_r.y, size_r) == ("CAMERA", x + (136 - 90) / 2, y + 72, 30)
  assert len(boxes) == 2 and boxes[0].x == at_n.x and boxes[1].y > boxes[0].y + boxes[0].height  # their ink, the reason under the number


# ---- the clock page -------------------------------------------------------------------------------------------------------------
def test_clock_page_shows_the_limit_while_the_plan_does_and_its_2_s_tail(page):
  rows = shown(cp_of("tesla"), [CAMERA] * 30 + [{}] * 60)  # the ③ planner: 1.5 s of a camera 30 cap, then none
  assert rows[10][1] == ld.CAMERA and rows[-1] == (0, ld.NONE)
  for _ in range(80):  # the set speed shown after engaging is gone
    page.frame()
  drawn = []
  for kph, reason in rows:
    page.feed.limit = (kph, reason)
    drawn.append(yellow(page.frame()) > 50)
  assert drawn == [kph > 0 for kph, _ in rows]
  tail = [i for i, (kph, _) in enumerate(rows) if kph > 0]
  assert tail[-1] - 30 >= 38  # shown on for 2 s after the cap ended, then off


def test_clock_page_set_speed_frame_for_frame_as_the_driving_page(page):
  driving = page.new_view()

  def both():
    ui_state.screen_mode = SCREEN_MODE_CLOCK
    page.frame()
    clock_alpha = page.view._hud_renderer._set_speed_alpha
    ui_state.screen_mode = SCREEN_MODE_DRIVING
    driving.render(RECT)
    return clock_alpha, driving._hud_renderer._set_speed_alpha

  for _ in range(80):
    both()
  page.feed.set_kph = 90.0  # the driver changes the set speed
  alphas = [both() for _ in range(80)]
  assert all(abs(a - b) < 1e-9 for a, b in alphas)
  visible = [a >= 1e-2 for a, _ in alphas]
  # from the frame after the change (its own frame: 0 s since the change, not shown) for 2.5 s (50 frames) and the fade out
  assert not visible[0] and visible[1] and visible[45] and not visible[-1]
  assert 50 <= visible.index(False, 1) <= 65  # 50 frames, then 12 of the 0.1 s fade
  driving.close()


def test_the_set_speed_shows_with_the_limit_on_both_pages(page):
  # janpoo 12/11 12:52:45: the set speed (MAX) also while the limit display shows, its 2 s tail included, then it fades out as before
  driving = page.new_view()
  rows = shown(cp_of("tesla"), [CAMERA] * 70 + [{}] * 60)  # 3.5 s of a camera 30 cap (longer than 2.5 s), then none

  def both(limit):
    page.feed.limit = limit
    ui_state.screen_mode = SCREEN_MODE_CLOCK
    page.frame()
    clock_alpha = page.view._hud_renderer._set_speed_alpha
    ui_state.screen_mode = SCREEN_MODE_DRIVING
    driving.render(RECT)
    return clock_alpha, driving._hud_renderer._set_speed_alpha

  for _ in range(80):  # the set speed after engaging is gone
    both((0, ld.NONE))
  assert both((0, ld.NONE))[0] < 1e-2
  alphas = [both(row) for row in rows]
  assert all(abs(a - b) < 1e-9 for a, b in alphas)
  on = [kph > 0 for kph, _ in rows]
  visible = [a >= 1e-2 for a, _ in alphas]
  end = on.index(False)  # the first frame after the 2 s tail
  assert end >= 108 and all(visible[:end])  # every frame of the limit and its tail, 5.4 s, past 2.5 s too
  assert end < visible.index(False, end) <= end + 13 and not visible[-1]  # then the 0.1 s fade out as after 2.5 s
  driving.close()


def test_the_clock_hides_while_overlapped_and_comes_back_in_the_same_place(page):
  page.offsets.append((16, 16))  # the clock at the top left of its area
  for _ in range(80):
    page.frame()
  place = page.view._clock_view.offset
  assert place == (16, 16) and page.glyphs[-1] == gui_app.frame
  page.calls.clear()
  page.feed.limit = (30, ld.CAMERA)
  covered = []
  for _ in range(20):
    screen = page.frame()
    covered.append(gui_app.frame)
  assert yellow(screen) > 50 and not set(page.glyphs) & set(covered)  # the limit, not one clock glyph
  page.feed.limit = (0, ld.NONE)
  fading = 0
  while page.view._hud_renderer._set_speed_alpha >= 1e-2 or fading == 0:  # the set speed shown with it fades out: hidden meanwhile
    page.frame()
    fading += 1
    assert fading < 20
  assert page.glyphs[-1] != gui_app.frame or page.view._hud_renderer._set_speed_alpha < 1e-2
  page.frame()
  assert page.glyphs[-1] == gui_app.frame and page.view._clock_view.offset == place  # back in the same place
  assert sum(1 for c in page.calls if c[1] == "render_clear_of") >= 20


def test_both_show_when_they_do_not_overlap(page, monkeypatch):
  # the set speed shows with the limit and always meets the clock on this screen; without a set speed number they can be apart
  page.feed.set_kph = 0.0
  page.offsets.append((16, 91))  # the clock at the bottom: under the limit's ink
  for _ in range(80):
    clock_only = page.frame()
  page.feed.limit = (30, ld.CAMERA)
  both = page.frame()
  assert page.glyphs[-1] == gui_app.frame and yellow(both) > 50
  monkeypatch.setattr(page.view._clock_view, "_draw", lambda rect, offset: None)
  limit_only = page.frame()
  a, b = clock_only[:, SIDE_PANEL_WIDTH:].max(axis=2) > 0, limit_only[:, SIDE_PANEL_WIDTH:].max(axis=2) > 0
  assert a.any() and b.any() and not (a & b).any()  # not one pixel of one on the other
  assert np.array_equal(both[:, SIDE_PANEL_WIDTH:].max(axis=2) > 0, a | b)


@pytest.mark.parametrize("kind", sorted(ALERTS))
def test_nothing_under_an_alert(page, monkeypatch, kind):
  limit_draws = []
  real = page.view._hud_renderer._kova_limit.draw_mici
  monkeypatch.setattr(page.view._hud_renderer._kova_limit, "draw_mici", lambda *a: limit_draws.append(gui_app.frame) or real(*a))
  for _ in range(80):
    page.frame()
  page.feed.limit = (30, ld.CAMERA)
  page.feed.set_kph = 90.0
  page.feed.alert = ALERTS[kind]
  for _ in range(15):  # the set speed fades out (0.1 s filter) as on the driving page
    page.frame()
  hidden = []
  for _ in range(20):
    page.frame()
    hidden.append(gui_app.frame)
    assert page.view._hud_renderer._set_speed_alpha < 1e-2
  assert not set(limit_draws) & set(hidden) and not set(page.glyphs) & set(hidden)  # no limit display, the clock hidden as before


@pytest.mark.parametrize("what", ["camera30", "set_speed", "both"])
def test_route_guidance_all_drawn_below_the_display(app, page, monkeypatch, what):  # noqa: F811
  page.feed.route = True
  for _ in range(80):
    page.frame()
  page.feed.limit = (30, ld.CAMERA) if what != "set_speed" else (0, ld.NONE)
  page.feed.set_kph = 90.0 if what != "camera30" else 100.0
  for _ in range(10):  # the set speed faded in
    page.frame()
  drawn, icons = {}, []
  for name in ("_draw_arrow", "_draw_distance", "_draw_eta"):
    real = getattr(page.view._clock_route_view, name)
    monkeypatch.setattr(page.view._clock_route_view, name, lambda box, *a, real=real, name=name: (drawn.setdefault(name, box), real(box, *a))[1])
  for name in ("draw_gps_icon", "draw_route_icon", "draw_map_icon"):
    real = getattr(clock_route_view, name)
    monkeypatch.setattr(clock_route_view, name, lambda box, color, real=real: icons.append(box) or real(box, color))
  page.frame()
  assert set(drawn) == {"_draw_arrow", "_draw_distance", "_draw_eta"} and len(icons) == 3  # arrow, distance, ETA and the three icons
  area = page.calls[-1][2][0]
  assert page.calls[-1][:2] == ("ClockRouteView", "render") and 100 < area.y < 140 and abs(area.y + area.height - H) < 1e-3
  box = clock_route_view.layout(area)
  assert box.arrow.height >= 30 and box.distance.height >= 30  # smaller (136 and 166 in the whole area)
  real_route = page.view._clock_route_view._render
  monkeypatch.setattr(page.view._clock_route_view, "_render", lambda rect: None)
  line = page.frame()[:, SIDE_PANEL_WIDTH:].max(axis=2) > 0  # the display alone
  monkeypatch.setattr(page.view._clock_route_view, "_render", real_route)
  next(app)  # route guidance alone in the same area
  page.feed()
  page.view._clock_route_view.render(area)
  route = np.flipud(rl.cpu.screen()[..., :3])[:, SIDE_PANEL_WIDTH:].max(axis=2) > 0
  rows_line, rows_route = np.nonzero(line.any(axis=1))[0], np.nonzero(route.any(axis=1))[0]
  assert len(rows_line) and len(rows_route) and rows_line.max() < rows_route.min()  # the line above, route guidance below: no overlap
  assert (yellow(page.frame()) > 50) == (what != "set_speed")


def test_no_display_calls_what_the_clock_page_called_before(page):
  for _ in range(80):  # the set speed after engaging fades out
    page.frame()
  page.calls.clear()
  for _ in range(10):
    page.frame()
  page.feed.alert = ALERTS["normal"]
  for _ in range(10):
    page.frame()
  page.feed.alert = None
  while page.view._alert_renderer._prev_alert is not None:
    page.frame()
  page.feed.route = True
  for _ in range(5):
    page.frame()
  names = [(widget, name) for widget, name, _ in page.calls]
  assert ("ClockView", "render_clear_of") not in names
  assert names[:10] == [("ClockView", "render")] * 10 and names[10:20] == [("ClockView", "hide_under_alert")] * 10
  assert names[-5:] == [("ClockRouteView", "render")] * 5  # in the whole clock area, as before
  assert all((c[2][0].x, c[2][0].y, c[2][0].width, c[2][0].height) == (CONTENT.x, CONTENT.y, CONTENT.width, CONTENT.height) for c in page.calls[-5:])
  assert page.calls[-1][2][0] is page.view._content_rect


@pytest.mark.parametrize("fields", [{"openpilotLongitudinalControl": False}, {"dashcamOnly": True}])
def test_no_limit_display_without_openpilot_longitudinal_or_dashcam(page, fields):
  rows = shown(cp_of("tesla", **fields), [CAMERA] * 30 + [{}] * 10)
  assert all(kph == 0 for kph, _ in rows)
  for _ in range(80):
    page.frame()
  for kph, reason in rows:
    page.feed.limit = (kph, reason)
    assert yellow(page.frame()) == 0
