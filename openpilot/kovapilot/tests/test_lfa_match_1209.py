"""mici 화면 핸들 그림: 초록 = 콤마가 실제로 조향할 때만(carControl.latActive, preEnabled 아님) — 크루즈 중 악셀·핸들 힘(overriding) 때도
초록, 크루즈 켠 채 정차 등 콤마가 쉬면 회색(흰색 그림), 지금 주황(steerRequired)은 그대로 주황. 빛남·흐림은 그대로
(kova_lfamatch2_1209, janpoo 12/09 20:23 '콤마가 제어중일때는 콤마 상태 값이랑 맞추면되', 20:35 정차 A).

mici steering wheel: green only while openpilot steers (carControl.latActive, not preEnabled), also with gas or driver torque
(overriding); gray (white picture) while it pauses, e.g. stopped with cruise on; today's orange (steerRequired) stays orange.
Glow and dimming stay as they were.
"""
import itertools
from types import SimpleNamespace
from unittest.mock import patch

import numpy as np
import pytest

from openpilot.cereal import log
from openpilot.selfdrive.ui.mici.onroad import DIMMED_ICON_ALPHA, hud_renderer, status
from openpilot.selfdrive.ui.mici.onroad.hud_renderer import (HudRenderer, WHEEL_GREEN, WHEEL_ORANGE, WHEEL_WHITE, kova_wheel_colors,
                                                            kova_wheel_steers)
from openpilot.selfdrive.ui.mici.onroad.status import OVERRIDE_HOLD, StatusFade, lerp_color
from openpilot.selfdrive.ui.ui_state import UIState, UIStatus

State = log.SelfdriveState.OpenpilotState
FPS = hud_renderer.gui_app.target_fps
SETTLE = 200  # frames: the 0.25 s fades reach their end value
RECT = hud_renderer.rl.Rectangle(0, 0, 200, 240)

GREEN = (WHEEL_GREEN.r, WHEEL_GREEN.g, WHEEL_GREEN.b)
WHITE = (WHEEL_WHITE.r, WHEEL_WHITE.g, WHEEL_WHITE.b)
ORANGE = (WHEEL_ORANGE.r, WHEEL_ORANGE.g, WHEEL_ORANGE.b)

# (state, enabled) as selfdrived sends them
ENGAGED = (State.enabled, True)
OVERRIDING = (State.overriding, True)
PRE_ENABLED = (State.preEnabled, True)
DISENGAGED = (State.disabled, False)


class FakeSM:
  def __init__(self):
    self.msgs = {}
    self.updated = {"selfdriveState": False}
    self.recv_frame = {"selfdriveState": 0, "carControl": 0, "carState": 0}
    self.frame = 1

  def __getitem__(self, name):
    return self.msgs[name]


class Drive:
  """The real UIState status, StatusFade (0.3 s override hold) and HudRenderer wheel, one frame at a time."""

  def __init__(self, started=True, received=True):
    ui = object.__new__(UIState)
    ui._initialize()
    ui.sm = FakeSM()
    ui.started = started
    ui._started_prev = started
    ui._engaged_prev = False
    ui._started_frame = 0
    self.ui = ui
    self.received = received
    self.now = 100.0
    self.fade = StatusFade(0.1)  # KOVA kova_up10_1215: comma 1.0 StatusFade(rc), the 0.1 s the renderers use
    with self._patched():
      self.hud = HudRenderer()

  def _patched(self):
    tex = SimpleNamespace(width=hud_renderer.WHEEL_SIZE, height=hud_renderer.WHEEL_SIZE)
    return _Patches(self, tex)

  def frames(self, count, state_enabled, lat_active, critical=False):
    """Run count frames; returns [(rgb, wheel alpha, glow alpha)] per frame."""
    state, enabled = state_enabled
    out = []
    with self._patched() as calls:
      for _ in range(count):
        sm = self.ui.sm
        sm.frame += 1
        sm.msgs["selfdriveState"] = SimpleNamespace(state=state, enabled=enabled)
        sm.msgs["carControl"] = SimpleNamespace(latActive=lat_active)
        sm.msgs["carState"] = SimpleNamespace(steeringAngleDeg=0.0)
        if self.received:
          sm.recv_frame = dict.fromkeys(sm.recv_frame, sm.frame)
        sm.updated["selfdriveState"] = True
        self.ui._update_status()
        self.now += 1 / FPS
        calls.clear()
        self.hud.set_wheel_critical_icon(critical)
        self.hud._draw_steering_wheel(RECT)
        # kova_up10_1215 4부: comma 1.0 draws the wheel and its highlight (glow_highlight_texture), the glow picture of before
        # (_wheel_effect_textures) is gone - the third value is the highlight's alpha now
        wheel, highlight = calls
        out.append(((wheel.r, wheel.g, wheel.b), wheel.a, highlight.a))
    return out

  def settle(self, state_enabled, lat_active, critical=False):
    return self.frames(SETTLE, state_enabled, lat_active, critical)[-1]


class _Patches:
  def __init__(self, drive, tex):
    self.drive, self.tex, self.calls, self.ps = drive, tex, [], []

  def __enter__(self):
    d = self.drive

    def record(texture, source, dest, origin, rotation, tint):
      self.calls.append(SimpleNamespace(r=tint.r, g=tint.g, b=tint.b, a=tint.a))

    self.ps = [patch.object(hud_renderer.gui_app, "texture", return_value=self.tex),
               patch.object(hud_renderer.gui_app, "font", return_value=None),
               patch.object(hud_renderer, "TorqueBar"),
               patch.object(hud_renderer, "ui_state", d.ui),
               patch.object(status, "ui_state", d.ui),
               patch.object(hud_renderer, "status_fade", d.fade),
               patch.object(status.rl, "get_time", side_effect=lambda: d.now),
               patch.object(hud_renderer.rl, "draw_texture_pro", side_effect=record)]
    for p in self.ps:
      p.start()
    return self.calls

  def __exit__(self, *exc):
    for p in reversed(self.ps):
      p.stop()


def color(state_enabled, lat_active, critical=False):
  return Drive().settle(state_enabled, lat_active, critical)[0]


# --- the table (janpoo 12/09 20:35 정차 A) ---

@pytest.mark.parametrize("state_enabled, lat_active, expected", [
  (ENGAGED, True, GREEN),  # 크루즈 + 콤마 조향
  (ENGAGED, False, WHITE),  # 크루즈 켠 채 정차: 콤마가 쉼 → 회색 (지금은 초록)
  (OVERRIDING, True, GREEN),  # 크루즈 중 악셀·핸들 힘, 콤마 조향 이어 감 → 초록 (지금은 회색)
  (OVERRIDING, False, WHITE),
  (PRE_ENABLED, True, WHITE),  # preEnabled 는 latActive 여도 초록 아님
  (PRE_ENABLED, False, WHITE),
  (DISENGAGED, True, GREEN),  # 항시 조향(크루즈 없이 콤마 조향)
  (DISENGAGED, False, WHITE),
])
def test_green_only_while_openpilot_steers(state_enabled, lat_active, expected):
  assert color(state_enabled, lat_active) == expected


# orange where today's code shows orange: steerRequired while OVERRIDE (overriding, preEnabled) or DISENGAGED
@pytest.mark.parametrize("state_enabled", [OVERRIDING, PRE_ENABLED, DISENGAGED])
@pytest.mark.parametrize("lat_active", [True, False])
def test_todays_orange_stays_orange(state_enabled, lat_active):
  assert color(state_enabled, lat_active, critical=True) == ORANGE


def test_engaged_paused_with_steer_required_is_orange():
  # new: engaged but not steering (stopped) with a steerRequired alert shows orange (today green)
  assert color(ENGAGED, False, critical=True) == ORANGE


def test_engaged_steering_with_steer_required_stays_green():
  # as today: engaged and steering, the green wins over the steerRequired orange
  assert color(ENGAGED, True, critical=True) == GREEN


def test_override_hold_and_end_stay_green():
  # gas pressed for 1 s while openpilot steers, then released: green all along, no gray blink at the 0.3 s hold or after
  d = Drive()
  d.settle(ENGAGED, True)
  frames = d.frames(FPS, OVERRIDING, True) + d.frames(round(OVERRIDE_HOLD * FPS) + SETTLE, ENGAGED, True)
  assert {rgb for rgb, _, _ in frames} == {GREEN}


def test_override_without_steering_then_engaged_fades_in():
  d = Drive()
  d.settle(OVERRIDING, False)
  first = d.frames(1, ENGAGED, True)[0][0]
  assert first not in (GREEN, WHITE)  # a 0.25 s fade, not a jump
  assert d.settle(ENGAGED, True)[0] == GREEN


def test_fade_end_values():
  d = Drive()
  assert d.settle(ENGAGED, False)[0] == WHITE
  fade_in = [rgb for rgb, _, _ in d.frames(SETTLE, ENGAGED, True)]
  assert fade_in[0] not in (GREEN, WHITE) and fade_in[-1] == GREEN
  # the red channel falls monotonically toward the green end value
  reds = [rgb[0] for rgb in fade_in]
  assert all(a >= b for a, b in zip(reds, reds[1:], strict=False))
  fade_out = [rgb for rgb, _, _ in d.frames(SETTLE, ENGAGED, False)]
  assert fade_out[0] not in (GREEN, WHITE) and fade_out[-1] == WHITE


def test_not_started_or_no_carcontrol_this_drive_is_white():
  d = Drive(started=False)
  assert d.settle(DISENGAGED, True)[0] == WHITE
  d = Drive(received=False)  # carControl not received since this drive started (last drive's message)
  assert d.settle(ENGAGED, True)[0] == WHITE


# --- glow and dimming as before (only the color changed) ---

@pytest.mark.parametrize("state_enabled, lat_active, critical, wheel_alpha, glow_alpha", [
  (ENGAGED, True, False, 255, 255),
  (ENGAGED, False, False, 255, 255),  # white now, glow as before
  (OVERRIDING, True, False, 255, 0),  # green now, no glow as before
  (OVERRIDING, False, False, 255, 0),
  (DISENGAGED, True, False, 255, 255),  # always-on steering: bright as before
  (DISENGAGED, False, False, int(255 * DIMMED_ICON_ALPHA), 0),  # dimmed as before
  # kova_up10_1215 4부: steerRequired (critical) lit the glow picture; comma 1.0 has none and lights its highlight only engaged or
  # with always-on steering - the wheel itself stays bright orange as before
  (DISENGAGED, False, True, 255, 0),
  (OVERRIDING, True, True, 255, 0),
])
def test_glow_and_dimming_unchanged(state_enabled, lat_active, critical, wheel_alpha, glow_alpha):
  _, wheel, glow = Drive().settle(state_enabled, lat_active, critical)
  assert abs(wheel - wheel_alpha) <= 1
  assert abs(glow - glow_alpha) <= 1


# --- the small pure functions the drawing calls ---

@pytest.mark.parametrize("state", list(State.schema.enumerants.values()))
@pytest.mark.parametrize("lat_active", [True, False])
def test_wheel_steers(state, lat_active):
  assert kova_wheel_steers(lat_active, state) == (lat_active and state != State.preEnabled)


def rgb(c):
  return (c.r, c.g, c.b)


@pytest.mark.parametrize("critical", [0.0, 1.0])
@pytest.mark.parametrize("steers", [0.0, 1.0])
def test_wheel_colors_end_values(critical, steers):
  colors = kova_wheel_colors(critical, steers)
  assert colors[UIStatus.OVERRIDE] == colors[UIStatus.DISENGAGED]
  others = ORANGE if critical else (GREEN if steers else WHITE)
  engaged = GREEN if steers else (ORANGE if critical else WHITE)
  assert rgb(colors[UIStatus.OVERRIDE]) == others
  assert rgb(colors[UIStatus.ENGAGED]) == engaged


def todays_colors(critical, lateral_only):
  # 64f8af717 _draw_steering_wheel, for comparison
  idle = lerp_color(lerp_color(WHEEL_WHITE, WHEEL_ORANGE, critical), WHEEL_GREEN, lateral_only * (1 - critical))
  return {UIStatus.ENGAGED: WHEEL_GREEN, UIStatus.OVERRIDE: idle, UIStatus.DISENGAGED: idle}


def shares(c):
  """(green, orange, white) shares of a wheel color"""
  m = np.array([GREEN, ORANGE, WHITE], dtype=float).T
  return np.linalg.solve(m, np.array(rgb(c), dtype=float))


def mix(colors, w_engaged):
  return lerp_color(colors[UIStatus.OVERRIDE], colors[UIStatus.ENGAGED], w_engaged)


GRID = [0.0, 0.25, 0.5, 0.6, 0.75, 0.9, 1.0]


def test_orange_never_weaker_than_today():
  # also mid-fade: the orange share is at least today's, so a mostly orange wheel today is mostly orange now
  for critical, steers, lateral_only, w_engaged in itertools.product(GRID, repeat=4):
    case = (critical, steers, lateral_only, w_engaged)
    new = shares(mix(kova_wheel_colors(critical, steers), w_engaged))
    old = shares(mix(todays_colors(critical, lateral_only), w_engaged))
    assert new[1] >= old[1] - 0.02, case  # color rounding
    if old[1] > 0.52:
      assert new[1] > 0.5, case
    if critical == 1.0 and w_engaged == 0.0:
      assert rgb(mix(kova_wheel_colors(critical, steers), w_engaged)) == ORANGE, case
