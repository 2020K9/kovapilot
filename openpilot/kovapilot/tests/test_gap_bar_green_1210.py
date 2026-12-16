"""mici 차간 거리 막대: 크루즈가 켜져 있으면(화면 상태 ENGAGED·OVERRIDE — 악셀·핸들 힘 중도) 켜진 칸(간격 칸 수만큼)을 초록으로,
꺼진 칸은 지금처럼 흐린 흰색. 크루즈 꺼짐·시동 전·종방향 아님은 지금과 같음. 간격을 바꿀 때 2.5 s 반짝임(바뀐 칸 하나만 빛 그림)은
그대로(kova_gapgreen_1210, janpoo 12/10 07:33 '크루즈가 active 상태일때는 콤마의 차간 거리의 막대를 초록색으로').

mici distance bars: while cruise is on (UI status engaged or override, also with gas or steering torque) the lit bars are green,
the unlit ones the dim white as before. Cruise off, offroad and no longitudinal control are unchanged, and so is the 2.5 s glow of
the changed level (only that bar uses the glow picture). Through the real UIState status, StatusFade and LongIndicator._render;
every colour is read back from rl.draw_texture_ex.
"""
import contextlib
from types import SimpleNamespace
from unittest.mock import patch

import pytest

from openpilot.cereal import log
from openpilot.selfdrive.ui.mici.onroad import DIMMED_ICON_ALPHA, long_indicator, status
from openpilot.selfdrive.ui.mici.onroad.long_indicator import (BAR_CRUISE_GREEN, BAR_GREEN_SIZE, BAR_GREEN_WIDTHS, BAR_SIZE, BAR_WIDTHS,
                                                               BAR_Y, HIGHLIGHT_TIME, LongIndicator)
from openpilot.selfdrive.ui.mici.onroad.status import StatusFade
from openpilot.selfdrive.ui.ui_state import UIState, UIStatus

State = log.SelfdriveState.OpenpilotState
FPS = long_indicator.gui_app.target_fps
SETTLE = 400  # frames: every fade reaches its end value
RECT = long_indicator.rl.Rectangle(0, 0, 72, 240)
TOL = 1.5 / 255  # a drawn alpha is a whole number 0..255

GREEN = (BAR_CRUISE_GREEN.r, BAR_CRUISE_GREEN.g, BAR_CRUISE_GREEN.b)
WHITE = (255, 255, 255)
LIT, UNLIT = 0.9, 0.35  # bar alpha, as before
DIM = DIMMED_ICON_ALPHA / 0.9  # the whole indicator while disengaged, as before

# (state, enabled) as selfdrived sends them
ENGAGED = (State.enabled, True)
OVERRIDING = (State.overriding, True)  # gas or steering torque
PRE_ENABLED = (State.preEnabled, True)  # the override status too
DISENGAGED = (State.disabled, False)
CRUISE_ON = {"engaged": ENGAGED, "overriding": OVERRIDING, "pre_enabled": PRE_ENABLED}
LEVELS = [(levels, p) for levels in (3, 4) for p in range(levels)]


def fake_texture(name, width, height, keep_aspect_ratio=False):
  return SimpleNamespace(name=name.split("/")[-1].removesuffix(".png"), width=width, height=height)


class FakeSM:
  def __init__(self):
    self.msgs = {}
    self.updated = {"selfdriveState": False}
    self.recv_frame = dict.fromkeys(("selfdriveState", "carControl", "radarState", "longitudinalPlan"), 0)
    self.alive = {"longitudinalPlan": True, "radarState": True, "selfdriveState": True}
    self.valid = {"longitudinalPlan": True, "radarState": True, "selfdriveState": True}
    self.frame = 1

  def __getitem__(self, name):
    return self.msgs[name]


class Drive:
  """The real UIState status, StatusFade and LongIndicator._render, one frame at a time; draws read from rl.draw_texture_ex."""

  def __init__(self, levels=3, personality=0, started=True, received=True, has_long=True, has_lead=False):
    ui = object.__new__(UIState)
    ui._initialize()
    ui.sm = FakeSM()
    ui.started = started
    ui._started_prev = started
    ui._engaged_prev = False
    ui._started_frame = 0
    ui.has_longitudinal_control = has_long
    ui.personality_param = personality
    ui.personality_levels_param = levels
    self.ui, self.received, self.has_lead = ui, received, has_lead
    self.levels, self.personality = levels, personality
    self.now = 100.0
    self.fade = StatusFade(0.1)  # KOVA kova_up10_1215: comma 1.0 StatusFade(rc), the 0.1 s the renderers use
    self.calls = []
    with self._patched():
      self.ind = LongIndicator()
    self.ind.set_should_draw(True)

  @contextlib.contextmanager
  def _patched(self):
    def record(texture, pos, rotation, scale, color):
      self.calls.append(SimpleNamespace(name=texture.name, w=texture.width, h=texture.height, x=pos.x, y=pos.y,
                                        rgb=(color.r, color.g, color.b), a=color.a / 255))

    with (patch.object(long_indicator.gui_app, "texture", side_effect=fake_texture),
          patch.object(long_indicator, "ui_state", self.ui),
          patch.object(status, "ui_state", self.ui),
          patch.object(long_indicator, "status_fade", self.fade),
          patch.object(long_indicator.rl, "get_time", side_effect=lambda: self.now),
          patch.object(long_indicator.rl, "draw_texture_ex", side_effect=record)):
      yield

  def frames(self, count, state_enabled, personality=None):
    """Run count frames; returns the draws of every frame (self.cruise: 1 - the disengaged status weight of every frame)."""
    if personality is not None:
      self.personality = personality
      self.ui.personality_param = personality
    state, enabled = state_enabled
    out = []
    self.cruise = []
    with self._patched():
      for _ in range(count):
        sm = self.ui.sm
        sm.frame += 1
        sm.msgs["selfdriveState"] = SimpleNamespace(state=state, enabled=enabled, personality=SimpleNamespace(raw=self.personality),
                                                    personalityLevels=self.levels)
        sm.msgs["kovaSelfdriveState"] = sm.msgs["selfdriveState"]  # kova_up10_1215 5부 B: personalityLevels is in kovaSelfdriveState
        sm.msgs["carControl"] = SimpleNamespace(latActive=enabled)
        sm.msgs["longitudinalPlan"] = SimpleNamespace(hasLead=self.has_lead)
        sm.msgs["radarState"] = SimpleNamespace(leadTwo=SimpleNamespace(present=False))
        if self.received:
          sm.recv_frame = dict.fromkeys(sm.recv_frame, sm.frame)
        sm.updated["selfdriveState"] = True
        self.ui._update_status()
        self.now += 1 / FPS
        self.calls.clear()
        self.ind._render(RECT)
        out.append(list(self.calls))
        self.cruise.append(1 - self.fade.weight(UIStatus.DISENGAGED))  # the weight the dimming and the lead car used
    return out

  def settle(self, state_enabled, personality=None):
    return self.frames(SETTLE, state_enabled, personality)[-1]


def split(calls):
  """(bar pictures, glow pictures, lead car pictures) of one frame, bars in their order from the lead car down."""
  return ([c for c in calls if c.name == "distance_4"], [c for c in calls if c.name == "distance_4_green"],
          {c.name: c for c in calls if c.name in ("car", "car_green")})


def assert_bar(c, rgb, alpha):
  assert c.rgb == rgb
  assert c.a == pytest.approx(alpha, abs=TOL)


@pytest.mark.parametrize("state", list(CRUISE_ON), ids=list(CRUISE_ON))
@pytest.mark.parametrize("levels,personality", LEVELS)
def test_cruise_on_lit_bars_green_unlit_dim_white(levels, personality, state):
  bars, glows, _ = split(Drive(levels, personality).settle(CRUISE_ON[state]))
  assert len(bars) == len(glows) == levels
  for i, c in enumerate(bars):
    if i <= personality:  # personality + 1 lit bars
      assert_bar(c, GREEN, LIT)
    else:
      assert_bar(c, WHITE, UNLIT)
  assert all(g.a == 0 for g in glows)  # no glow without a change


@pytest.mark.parametrize("levels,personality", LEVELS)
def test_cruise_off_same_as_before(levels, personality):
  bars, glows, car = split(Drive(levels, personality).settle(DISENGAGED))
  for i, c in enumerate(bars):
    assert_bar(c, WHITE, (LIT if i <= personality else UNLIT) * DIM)
  assert all(g.a == 0 for g in glows)
  assert car["car"].rgb == car["car_green"].rgb == WHITE
  assert car["car"].a == pytest.approx(0.9 * DIM, abs=TOL)
  assert car["car_green"].a == 0


@pytest.mark.parametrize("state", [ENGAGED, OVERRIDING, PRE_ENABLED, DISENGAGED], ids=["engaged", "overriding", "pre_enabled", "disengaged"])
@pytest.mark.parametrize("levels", [3, 4])
def test_pictures_sizes_and_places_as_before(levels, state):
  calls = Drive(levels, levels - 1).settle(state)
  # the lead car, then every bar picture with its glow picture, in the same order as before
  assert [c.name for c in calls] == ["car", "car_green"] + ["distance_4", "distance_4_green"] * levels
  bars, glows, _ = split(calls)
  for i, (b, g) in enumerate(zip(bars, glows, strict=True)):
    assert (b.w, b.h) == (BAR_WIDTHS[levels][i], BAR_SIZE[1])
    assert (g.w, g.h) == (BAR_GREEN_WIDTHS[levels][i], BAR_GREEN_SIZE[1])
    assert (b.x, b.y) == ((RECT.width - b.w) / 2, BAR_Y[levels][i] - b.h / 2)
    assert (g.x, g.y) == ((RECT.width - g.w) / 2, BAR_Y[levels][i] - g.h / 2)


def test_only_the_colour_differs_between_cruise_on_and_off():
  for levels, personality in LEVELS:
    on, off = Drive(levels, personality).settle(ENGAGED), Drive(levels, personality).settle(DISENGAGED)
    assert [(c.name, c.w, c.h, c.x, c.y) for c in on] == [(c.name, c.w, c.h, c.x, c.y) for c in off]
    lit = split(on)[0][:personality + 1]
    assert all(c.rgb == GREEN for c in lit)


CHANGES = [(levels, p0, p1) for levels in (3, 4) for p0, p1 in ((0, levels - 1), (levels - 1, 0), (1, 2))]


@pytest.mark.parametrize("cruise", [True, False], ids=["cruise_on", "cruise_off"])
@pytest.mark.parametrize("levels,p0,p1", CHANGES)
def test_glow_only_on_the_changed_bar(levels, p0, p1, cruise):
  state = ENGAGED if cruise else DISENGAGED
  d = Drive(levels, p0)
  d.settle(state)
  shown = d.frames(round(1.0 * FPS), state, personality=p1)[-1]  # 1 s into the 2.5 s highlight
  bars, glows, _ = split(shown)
  full = 1 if cruise else DIM  # the whole indicator dims while disengaged, the glow too
  lit = [g for g in glows if g.a > 0.5 * full]
  assert [(g.name, g.w, g.h) for g in lit] == [("distance_4_green", BAR_GREEN_WIDTHS[levels][p1], BAR_GREEN_SIZE[1])]
  assert lit[0].y == BAR_Y[levels][p1] - BAR_GREEN_SIZE[1] / 2  # the changed bar: the last lit one
  assert lit[0].a == pytest.approx(full, abs=TOL)  # on top of the green bars as well
  assert lit[0].rgb == WHITE  # the glow picture in its own colours, as before
  assert bars[p1].a == pytest.approx(0.0, abs=TOL)  # the glow stands in for the changed bar, as before
  for i, c in enumerate(bars):
    if i < p1:
      assert_bar(c, GREEN if cruise else WHITE, LIT * full)
    elif i > p1:
      assert_bar(c, WHITE, UNLIT * full)
  # after the highlight: no glow, the changed bar lit like the others
  after = d.frames(round(HIGHLIGHT_TIME * FPS) + SETTLE, state)[-1]
  bars, glows, _ = split(after)
  assert all(g.a == 0 for g in glows)
  assert_bar(bars[p1], GREEN if cruise else WHITE, LIT * full)


@pytest.mark.parametrize("state", [ENGAGED, OVERRIDING], ids=["engaged", "overriding"])
def test_fades_with_the_status_weight_and_ends_exact(state):
  for levels, personality in LEVELS:
    d = Drive(levels, personality)
    d.settle(DISENGAGED)
    seen = []
    frames = d.frames(SETTLE, state)
    for frame, t in zip(frames, d.cruise, strict=True):
      lit = split(frame)[0][:personality + 1]
      for c in lit:
        assert c.rgb == (round(255 - 255 * t), 255, round(255 + (64 - 255) * t))
      seen.append(lit[0].rgb)
    # kova_up10_1215 4부: comma 1.0's StatusFade fades every change of status with its rc (0.1 s), override too (it showed at once
    # before): for both the first frame already mixes, no jump to green - still with the dimming and the lead car
    assert WHITE not in seen and seen[0] != GREEN
    assert [rgb[0] for rgb in seen] == sorted((rgb[0] for rgb in seen), reverse=True)  # never back toward white
    bars = split(d.settle(state))[0]
    for i, c in enumerate(bars):
      assert_bar(c, GREEN if i <= personality else WHITE, LIT if i <= personality else UNLIT)
    # and back off: fades to exactly the disengaged white
    back = [split(f)[0][0].rgb for f in d.frames(SETTLE, DISENGAGED)]
    assert [rgb[0] for rgb in back] == sorted(rgb[0] for rgb in back)
    assert back[-1] == WHITE
    bars = split(d.settle(DISENGAGED))[0]
    for i, c in enumerate(bars):
      assert_bar(c, WHITE, (LIT if i <= personality else UNLIT) * DIM)


@pytest.mark.parametrize("levels,personality", LEVELS)
def test_offroad_same_as_before(levels, personality):
  d = Drive(levels, personality, started=False)
  for state in (ENGAGED, DISENGAGED):  # offroad the status stays disengaged whatever selfdriveState says
    bars, _, _ = split(d.settle(state))
    for i, c in enumerate(bars):
      assert_bar(c, WHITE, (LIT if i <= personality else UNLIT) * DIM)


@pytest.mark.parametrize("state", [ENGAGED, OVERRIDING, DISENGAGED], ids=["engaged", "overriding", "disengaged"])
def test_not_drawn_without_longitudinal_or_before_selfdrive_state(state):
  # KOVA kova_up10_1215 (janpoo 12/16 07:14 '2번', 07:29 ④): without openpilot longitudinal comma 1.0 draws its stock-ACC speed dial
  # (158555d9c) here; our pictures (lead car, gap bars) are still not drawn. KOVA: 종방향 없으면 순정 다이얼만, 우리 그림은 안 그림.
  assert all(all(c.name == "speed_dial" for c in f) for f in Drive(has_long=False).frames(50, state))
  # KOVA kova_up10_1215 5부 (janpoo 12/16 12:41:53 '2.'): comma 1.0 keeps the indicator through ignition (#39466 81d479c4d) - before
  # selfdriveState of this drive it draws the remembered level (personality_param), the pictures of that level received (was: nothing).
  # KOVA: 시동 직후(selfdriveState 전)엔 저장된 칸(personality_param)으로 — 그 칸을 받은 뒤와 같은 그림(전: 안 그림).
  before = Drive(received=False, personality=0)
  before.ui.personality_param = 2  # remembered 2, the message not received yet says 0
  assert before.frames(50, state) == Drive(personality=2).frames(50, state)


@pytest.mark.parametrize("state", list(CRUISE_ON), ids=list(CRUISE_ON))
def test_lead_car_as_before(state):
  _, _, car = split(Drive(has_lead=True).settle(CRUISE_ON[state]))
  assert car["car"].rgb == car["car_green"].rgb == WHITE  # both pictures in their own colours
  assert car["car_green"].a == pytest.approx(1.0, abs=TOL)
  assert car["car"].a == pytest.approx(0.0, abs=TOL)


def test_draw_centered_number_is_alpha_colour_is_tint():
  drawn = []
  tex = SimpleNamespace(width=48, height=8)
  with patch.object(long_indicator.rl, "draw_texture_ex", side_effect=lambda t, pos, rot, scale, color: drawn.append(color)):
    LongIndicator._draw_centered(tex, RECT, 100, 0.5)
    LongIndicator._draw_centered(tex, RECT, 100, long_indicator.rl.Color(0, 255, 64, 200))
  assert [(c.r, c.g, c.b, c.a) for c in drawn] == [(255, 255, 255, 128), (0, 255, 64, 200)]
