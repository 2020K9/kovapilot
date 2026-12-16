"""KOVA kova_navoff_1211 (janpoo 12/11 14:31:13 '그냥 콤마에서 길안내를 꺼두자. 지우진 말고 쓰지 않게.'): the comma screen's route
guidance (the stock navigation (alpha)) is off by the KOVA switch, its code kept.
- switch on (`navigation_off.NAVIGATION_OFF` True, as pushed): with NavigationEnabled 1 and a destination set, ui_state's
  navigation_enabled is false at start and after a params update; navd and mapsd do not run, also while started; navcamd (the app's
  limits, cameras, bumps and turns) still runs onroad; the developer toggle 'navigation (alpha)' is hidden; the driving page draws no
  route panel and the clock page no route screen while no alert shows: the same widgets and camera area as without route guidance
  (the clock page pixel for pixel);
- switch off (False, tried here): as before - NavigationEnabled decides, the toggle shows (not on release builds), the route panel and
  the clock page's route screen are drawn (the code is still there).
Drawn headless with the real widgets, as test_clock_view.
KOVA: 스위치 켬(꺼 둠) = NavigationEnabled 1·목적지 있어도 길 안내 거짓(처음·갱신) · navd·mapsd 안 뜸(시동 켜져도) · navcamd 는 그대로 ·
개발자 토글 숨김 · 운전 화면 길 안내 칸 0·시계 화면 길 안내 0(알림 없을 때, 길 안내 없을 때와 같은 그림·자리, 시계 화면은 픽셀까지) ·
스위치 끔(False) = 지금 그대로.
"""
import os
import random
import time

import numpy as np
import pytest

import raylib_nb as rl

from opendbc.car.structs import car
from openpilot.cereal import messaging
from openpilot.common.params import Params
from openpilot.common.prefix import OpenpilotPrefix
from openpilot.kovapilot.display import navigation_off
from openpilot.kovapilot.display.screen_mode import SCREEN_MODE_CLOCK, SCREEN_MODE_DRIVING, ClockPlace, LocalClock
from openpilot.kovapilot.tests.test_clock_view import FIXED, CountingClient, _put, app, sm  # noqa: F401 (the fixtures)
from openpilot.selfdrive.ui.mici.onroad import SIDE_PANEL_WIDTH
from openpilot.selfdrive.ui.mici.onroad.navigation import PANEL_WIDTH
from openpilot.selfdrive.ui.ui_state import UIState, UIStatus, ui_state
from openpilot.system.manager.process_config import managed_processes, navigation

headless = pytest.mark.skipif(os.environ.get("RAYLIB_BACKEND") != "headless", reason="draws with the headless raylib backend")

W, H = 536, 240
RECT = rl.Rectangle(0, 0, W, H)
DT = 0.05  # s per frame of the fake clock (20 fps)
DESTINATION = {"latitude": 37.5665, "longitude": 126.978, "place_name": "Seoul"}


@pytest.fixture
def params_on():
  """a params folder of its own: the stock route guidance switched on (NavigationEnabled 1) and a destination set"""
  with OpenpilotPrefix():
    params = Params()
    params.put_bool("NavigationEnabled", True, block=True)
    params.put("NavDestination", DESTINATION, block=True)
    yield params


def fresh_state() -> UIState:
  """a UIState of its own (not the shared ui_state), built from the params folder in use"""
  state = object.__new__(UIState)
  state._initialize()
  return state


# ---- ui_state ------------------------------------------------------------------------------------------------------------------
def test_switch_on_as_pushed_ui_state_never_navigation_at_start_and_after_an_update(params_on):
  assert navigation_off.NAVIGATION_OFF is True  # janpoo 12/11 14:31:13
  assert params_on.get_bool("NavigationEnabled") and params_on.get("NavDestination") == DESTINATION
  state = fresh_state()
  assert state.navigation_enabled is False and state.nav_destination_set is True  # at start
  state.navigation_enabled = True  # whatever it held: the update reads it again
  state.update_params()
  assert state.navigation_enabled is False and state.nav_destination_set is True  # after an update
  assert navigation_off.navigation_enabled(params_on) is False


def test_switch_off_ui_state_follows_navigation_enabled_as_before(params_on, monkeypatch):
  monkeypatch.setattr(navigation_off, "NAVIGATION_OFF", False)
  state = fresh_state()
  assert state.navigation_enabled is True and state.nav_destination_set is True
  params_on.put_bool("NavigationEnabled", False, block=True)
  state.update_params()
  assert state.navigation_enabled is False
  params_on.put_bool("NavigationEnabled", True, block=True)
  state.update_params()
  assert state.navigation_enabled is True


# ---- processes -----------------------------------------------------------------------------------------------------------------
def test_switch_on_navd_and_mapsd_never_run_navcamd_still_runs_onroad(params_on):
  CP = car.CarParams.new_message()
  for name in ("navd", "mapsd"):
    assert managed_processes[name].should_run is navigation
    assert not managed_processes[name].should_run(True, params_on, CP)  # started, NavigationEnabled 1
    assert not managed_processes[name].should_run(False, params_on, CP)
  # the app's limits, cameras, bumps and turns (kovaNavigation): navcamd as before, onroad only
  assert managed_processes["navcamd"].should_run(True, params_on, CP)
  assert not managed_processes["navcamd"].should_run(False, params_on, CP)


def test_switch_off_navd_and_mapsd_follow_navigation_enabled_as_before(params_on, monkeypatch):
  monkeypatch.setattr(navigation_off, "NAVIGATION_OFF", False)
  CP = car.CarParams.new_message()
  for name in ("navd", "mapsd"):
    assert managed_processes[name].should_run(True, params_on, CP)
    assert not managed_processes[name].should_run(False, params_on, CP)
  params_on.put_bool("NavigationEnabled", False, block=True)
  assert not any(managed_processes[name].should_run(True, params_on, CP) for name in ("navd", "mapsd"))
  assert managed_processes["navcamd"].should_run(True, params_on, CP)


# ---- the developer toggle ------------------------------------------------------------------------------------------------------
@headless
@pytest.mark.parametrize("off, release, shown", [(True, False, False), (True, True, False), (False, False, True), (False, True, False)])
def test_developer_navigation_toggle_hidden_while_off(app, monkeypatch, off, release, shown):  # noqa: F811
  from openpilot.selfdrive.ui.mici.layouts.settings.developer import DeveloperLayoutMici
  monkeypatch.setattr(navigation_off, "NAVIGATION_OFF", off)
  monkeypatch.setattr(ui_state, "is_release", release)
  monkeypatch.setattr(ui_state, "_offroad_transition_callbacks", list(ui_state._offroad_transition_callbacks))
  layout = DeveloperLayoutMici()
  assert layout._navigation_toggle.is_visible is shown  # the toggle is still built (its code stays), hidden while off
  assert layout._joystick_toggle.is_visible is (not release)  # the other release blocked toggles as before
  assert layout._debug_mode_toggle.is_visible and layout._adb_toggle.is_visible


# ---- the driving page and the clock page ---------------------------------------------------------------------------------------
def feed(submaster):
  """one frame's messages: engaged, no alert, a route instruction (as navd would send one)"""
  for name in submaster.updated:
    submaster.updated[name] = False
  ss = messaging.new_message("selfdriveState")
  ss.selfdriveState.enabled, ss.selfdriveState.state = True, "enabled"
  _put(submaster, "selfdriveState", ss)
  cs = messaging.new_message("carState")
  cs.carState.vEgo, cs.carState.vCruiseCluster, cs.carState.vCruise = 20.0, 100.0, 100.0
  _put(submaster, "carState", cs)
  nav = messaging.new_message("navInstruction")
  nav.navInstruction.maneuverDistance, nav.navInstruction.maneuverModifier = 350.0, "left"
  nav.navInstruction.distanceRemaining, nav.navInstruction.timeRemaining = 3_200.0, 300.0
  _put(submaster, "navInstruction", nav)
  submaster.frame += 1


def run_page(app, submaster, monkeypatch, mode, enabled, destination, frames=30):  # noqa: F811
  """the onroad page in that mode for some frames with these route guidance flags: (what drew, the last screen, the camera area)"""
  from openpilot.selfdrive.ui.mici.onroad.augmented_road_view import AugmentedRoadView
  submaster.frame = 1
  for name, value in (("sm", submaster), ("started", True), ("ignition", True), ("started_time", time.monotonic()), ("_started_frame", 0),
                      ("screen_mode", mode), ("navigation_enabled", enabled), ("nav_destination_set", destination),
                      ("is_metric", True), ("status", UIStatus.ENGAGED)):
    monkeypatch.setattr(ui_state, name, value)
  for name in ("gpsLocation", "gpsLocationExternal"):
    submaster.valid[name] = False
  now = [1000.0]
  monkeypatch.setattr(rl, "get_time", lambda: now[0])
  view = AugmentedRoadView()
  view.set_rect(RECT)
  view._clients = {stream: CountingClient() for stream in view._clients}
  view.client = view._clients[view.stream_type]
  view._clock_view._place = ClockPlace(random.Random(1211))
  view._clock_view._clock = LocalClock(localtime=lambda: FIXED, time_valid=lambda: True)
  calls = []
  for widget, name in ((view._navigation, "render"), (view._clock_route_view, "render"), (view._clock_view, "render"),
                       (view._clock_view, "render_clear_of")):
    real = getattr(widget, name)
    monkeypatch.setattr(widget, name, lambda *a, real=real, widget=widget: calls.append(type(widget).__name__) or real(*a))
  # kova_up10_1215 4부: comma 1.0 calls the confidence ball's render every frame and hides it with set_hidden (route guidance shown,
  # an alert) - it counts as drawn only when not hidden (before, the call itself was left out)
  ball = view._confidence_ball
  real_ball = ball.render
  monkeypatch.setattr(ball, "render", lambda *a: (None if ball._hidden else calls.append("ConfidenceBall")) or real_ball(*a))
  try:
    for _ in range(frames):
      next(app)
      now[0] += DT
      feed(submaster)
      view.render(RECT)
    screen = np.flipud(rl.cpu.screen()[..., :3]).copy()
    area = (view._content_rect.x, view._content_rect.width)
  finally:
    view.close()
  return calls, screen, area


@headless
@pytest.mark.parametrize("mode", [SCREEN_MODE_DRIVING, SCREEN_MODE_CLOCK])
def test_switch_on_pages_draw_no_route_guidance_as_without_it(app, sm, params_on, monkeypatch, mode):  # noqa: F811
  state = fresh_state()  # NavigationEnabled 1, a destination set: what the page reads, from the real params path
  assert state.navigation_enabled is False and state.nav_destination_set is True
  calls, screen, area = run_page(app, sm, monkeypatch, mode, state.navigation_enabled, state.nav_destination_set)
  assert not {"NavigationPanel", "ClockRouteView"} & set(calls)
  assert ("ClockView" if mode == SCREEN_MODE_CLOCK else "ConfidenceBall") in calls  # the clock / the confidence ball, as without
  assert area == (SIDE_PANEL_WIDTH, W - SIDE_PANEL_WIDTH)  # the side panel on the left, as without route guidance
  calls0, screen0, area0 = run_page(app, sm, monkeypatch, mode, False, False)  # no route guidance at all
  assert calls == calls0 and area == area0  # the same widgets drawn, frame for frame, in the same camera area
  if mode == SCREEN_MODE_CLOCK:  # the camera free page pixel for pixel (the driving page's camera view looks at VisionIPC streams other
    assert np.array_equal(screen, screen0)  # tests may serve at the same time; its pixels are compared in the pictures, RESULT 3)


@headless
@pytest.mark.parametrize("mode", [SCREEN_MODE_DRIVING, SCREEN_MODE_CLOCK])
def test_switch_off_pages_draw_route_guidance_as_before(app, sm, params_on, monkeypatch, mode):  # noqa: F811
  monkeypatch.setattr(navigation_off, "NAVIGATION_OFF", False)
  state = fresh_state()
  assert state.navigation_enabled and state.nav_destination_set
  calls, screen, area = run_page(app, sm, monkeypatch, mode, state.navigation_enabled, state.nav_destination_set)
  if mode == SCREEN_MODE_DRIVING:
    assert "NavigationPanel" in calls and "ConfidenceBall" not in calls and "ClockRouteView" not in calls
    assert area == (0, W - PANEL_WIDTH)  # the route panel at the right edge, as before
  else:
    assert "ClockRouteView" in calls and "NavigationPanel" not in calls and "ClockView" not in calls
  _, screen0, _ = run_page(app, sm, monkeypatch, mode, False, False)
  assert not np.array_equal(screen, screen0)  # the route guidance shows on the screen (the pixel check above sees it)
