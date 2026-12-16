"""mici 종방향 표시: 간격 막대는 3칸·4칸 모두 가장 큰 막대 그림 하나로 같은 간격, 앞차 아이콘은 종방향 켜짐+앞차면 계획 출처 상관없이 초록.
둘째 앞차(radarState leadTwo)만 있어도 초록(kova_lead2_1202, janpoo 12/02 16:55 정할 것 1 A).

mici longitudinal indicator: every distance bar (three or four levels) is the largest bar picture at one pitch,
and the lead car is green whenever engaged with a lead, whatever the plan source, also with the second lead alone.
"""
from types import SimpleNamespace
from unittest.mock import patch

import pytest

from openpilot.cereal import log
from openpilot.selfdrive.ui.mici.onroad import long_indicator
from openpilot.selfdrive.ui.mici.onroad.long_indicator import LongIndicator
from openpilot.selfdrive.ui.ui_state import UIStatus

SOURCES = list(log.LongitudinalPlan.LongitudinalPlanSource.schema.enumerants)
RECT = SimpleNamespace(x=0, y=0, width=72, height=240)
BAR_W, BAR_H = 48, 8  # distance_4 drawn slimmer, the last bar (next to the wheel)
GREEN_W, GREEN_H = 72, 25  # distance_4_green, same scale as the bar
# trapezoid (janpoo 12/03): the first bar is half the last, the ones between narrow evenly
BAR_WS = {3: (24, 36, 48), 4: (24, 32, 40, 48)}
GREEN_WS = {3: (36, 54, 72), 4: (36, 48, 60, 72)}
CAR_Y, CAR_H = 100, 27
WHEEL_TOP = RECT.height - 36 - 52 / 2  # 52 px steering wheel centered 36 px from the bottom
FRAMES = 300  # lets the crossfade filters settle


def fake_texture(name, width, height, keep_aspect_ratio=False):
  return SimpleNamespace(name=name.split("/")[-1].removesuffix(".png"), width=width, height=height)


class FakeSM(dict):
  pass


def make_ui(levels=3, personality=0, has_lead=False, source="cruise", alive=True, lead_two=False, radar_alive=True,
            radar_valid=True, radar_this_drive=True):
  # radarState (kova_lead2_1202): no second lead by default, alive, valid and received since this drive started
  sm = FakeSM(selfdriveState=SimpleNamespace(personality=SimpleNamespace(raw=personality), personalityLevels=levels),
              longitudinalPlan=SimpleNamespace(hasLead=has_lead, longitudinalPlanSource=source),
              radarState=SimpleNamespace(leadOne=SimpleNamespace(present=has_lead), leadTwo=SimpleNamespace(present=lead_two)))
  sm["kovaSelfdriveState"] = sm["selfdriveState"]  # kova_up10_1215 5부 B: personalityLevels is in kovaSelfdriveState
  sm.alive = {"longitudinalPlan": alive, "radarState": radar_alive, "selfdriveState": True}
  sm.valid = {"longitudinalPlan": True, "radarState": radar_valid, "selfdriveState": True}
  this_drive = {"selfdriveState": True, "radarState": radar_this_drive}
  return SimpleNamespace(sm=sm, started=True, personality_param=personality, personality_levels_param=levels,
                         has_longitudinal_control=True, received_since_started=lambda service: this_drive.get(service, True))


class FakeFade:
  def __init__(self, status):
    self.status = status

  def weight(self, status):
    return 1.0 if status == self.status else 0.0


def frames(ui, draw, status=UIStatus.ENGAGED, count=1, before=None):
  """Run count frames of draw(indicator); returns the draw calls of the last frame."""
  calls = []

  def record(tex, rect, y, alpha):
    calls.append(SimpleNamespace(name=tex.name, w=tex.width, h=tex.height, y=y, alpha=alpha))

  with (patch.object(long_indicator.gui_app, "texture", side_effect=fake_texture),
        patch.object(long_indicator, "ui_state", ui),
        patch.object(long_indicator, "status_fade", FakeFade(status)),
        patch.object(long_indicator.rl, "get_time", return_value=100.0),
        patch.object(LongIndicator, "_draw_centered", side_effect=record)):
    ind = LongIndicator()
    if before is not None:
      before(ind)
    for _ in range(count):
      calls.clear()
      draw(ind)
  return calls


def bar_calls(levels, personality, **kw):
  return frames(make_ui(levels, personality), lambda ind: ind._draw_distance_bars(RECT, 1.0, True), **kw)


def lead_alphas(status=UIStatus.ENGAGED, **ui_kw):
  calls = frames(make_ui(**ui_kw), lambda ind: ind._draw_lead_car(RECT, 1.0), status=status, count=FRAMES)
  return {c.name: c.alpha for c in calls}


@pytest.mark.parametrize("levels", [3, 4])
def test_every_bar_is_the_largest_picture(levels):
  for personality in range(levels):
    calls = bar_calls(levels, personality)
    white = [c for c in calls if not c.name.endswith("_green")]
    green = [c for c in calls if c.name.endswith("_green")]
    assert [(c.name, c.w, c.h) for c in white] == [("distance_4", w, BAR_H) for w in BAR_WS[levels]]
    assert [(c.name, c.w, c.h) for c in green] == [("distance_4_green", w, GREEN_H) for w in GREEN_WS[levels]]


@pytest.mark.parametrize("levels", [3, 4])
def test_bars_are_a_trapezoid(levels):
  white = [c for c in bar_calls(levels, levels - 1) if not c.name.endswith("_green")]
  widths = [c.w for c in sorted(white, key=lambda c: c.y)]
  assert widths[-1] == BAR_W  # the bar next to the wheel keeps its width
  assert widths[0] == BAR_W / 2  # the farthest one is half of it
  steps = {b - a for a, b in zip(widths, widths[1:], strict=False)}
  assert len(steps) == 1 and steps.pop() > 0  # widening evenly toward the wheel


@pytest.mark.parametrize("levels", [3, 4])
def test_bars_stack_at_one_pitch_between_car_and_wheel(levels):
  ys = [c.y for c in bar_calls(levels, levels - 1) if not c.name.endswith("_green")]
  pitches = {b - a for a, b in zip(ys, ys[1:], strict=False)}
  assert len(pitches) == 1
  assert pitches.pop() >= BAR_H + 5  # same gap, at least 5 px between bars (janpoo 11/29: not crowded)
  assert ys[0] - BAR_H / 2 >= CAR_Y + CAR_H / 2  # below the lead car
  assert ys[-1] + BAR_H / 2 + 13 <= WHEEL_TOP  # at least 13 px above the steering wheel (janpoo 12/03: a bit more)


def test_three_and_four_levels_share_the_pitch_and_top():
  three = [c.y for c in bar_calls(3, 2) if not c.name.endswith("_green")]
  four = [c.y for c in bar_calls(4, 3) if not c.name.endswith("_green")]
  assert three == four[:3]


@pytest.mark.parametrize("levels", [3, 4])
def test_highlight_uses_the_largest_green_picture(levels):
  ui = make_ui(levels, 0)

  def change(ind):
    ind._draw_distance_bars(RECT, 1.0, True)
    ui.sm["selfdriveState"].personality.raw = levels - 1

  calls = frames(ui, lambda ind: ind._draw_distance_bars(RECT, 1.0, True), count=FRAMES, before=change)
  lit = [c for c in calls if c.name.endswith("_green") and c.alpha > 0.5]
  assert [(c.name, c.w, c.h) for c in lit] == [("distance_4_green", GREEN_W, GREEN_H)]
  assert lit[0].y == max(c.y for c in calls)


@pytest.mark.parametrize("source", SOURCES)
@pytest.mark.parametrize("status", [UIStatus.ENGAGED, UIStatus.OVERRIDE])
def test_lead_car_green_whenever_engaged_with_a_lead(source, status):
  a = lead_alphas(status=status, has_lead=True, source=source)
  assert a["car_green"] == pytest.approx(1.0, abs=1e-3)
  assert a["car"] == pytest.approx(0.0, abs=1e-3)


@pytest.mark.parametrize("source", SOURCES)
def test_lead_car_white_while_disengaged(source):
  a = lead_alphas(status=UIStatus.DISENGAGED, has_lead=True, source=source)
  assert a["car_green"] == pytest.approx(0.0, abs=1e-6)
  assert a["car"] == pytest.approx(0.9, abs=1e-3)


@pytest.mark.parametrize("kw", [{"has_lead": False}, {"has_lead": True, "alive": False}])
def test_no_lead_is_dim_white(kw):
  a = lead_alphas(**kw)
  assert a["car_green"] == pytest.approx(0.0, abs=1e-3)
  assert a["car"] == pytest.approx(0.35, abs=1e-3)


# --- the second lead (kova_lead2_1202, janpoo 12/02 16:55 decision 1 A) through the real draw path ------------------
# _render -> _draw_lead_car -> _draw_centered -> rl.draw_texture_ex: the alpha is read back from the drawn colour.

COLOR_TOL = 1.5 / 255  # the drawn colour is a whole number 0..255


def render_steps(ui, steps=(None,), status=UIStatus.ENGAGED, count=FRAMES):
  """For every step: apply it to the ui, render count frames; returns the lead car alphas drawn in each step's last frame."""
  drawn = []

  def record(texture, pos, rotation, scale, color):
    drawn.append((texture.name, color.a / 255))

  out = []
  with (patch.object(long_indicator.gui_app, "texture", side_effect=fake_texture),
        patch.object(long_indicator, "ui_state", ui),
        patch.object(long_indicator, "status_fade", FakeFade(status)),
        patch.object(long_indicator.rl, "get_time", return_value=100.0),
        patch.object(long_indicator.rl, "draw_texture_ex", side_effect=record)):
    ind = LongIndicator()
    ind.set_should_draw(True)
    for step in steps:
      if step is not None:
        step(ui.sm)
      for _ in range(count):
        drawn.clear()
        ind._render(RECT)
      out.append({name: alpha for name, alpha in drawn if name in ("car", "car_green")})
  return out


def rendered(status=UIStatus.ENGAGED, **ui_kw):
  return render_steps(make_ui(**ui_kw), status=status)[-1]


def assert_green(a):
  assert a["car_green"] == pytest.approx(1.0, abs=COLOR_TOL)
  assert a["car"] == pytest.approx(0.0, abs=COLOR_TOL)


def assert_dim_white(a):
  assert a["car_green"] == pytest.approx(0.0, abs=COLOR_TOL)
  assert a["car"] == pytest.approx(0.35, abs=COLOR_TOL)


@pytest.mark.parametrize("one,two", [(False, False), (True, False), (False, True), (True, True)])
def test_second_lead_green_like_the_first(one, two):
  # none: dim white; the first only, the second only (a car about to be ahead), both: green
  a = rendered(has_lead=one, lead_two=two)
  if one or two:
    assert_green(a)
  else:
    assert_dim_white(a)


@pytest.mark.parametrize("kw", [{"radar_this_drive": False}, {"radar_valid": False}, {"radar_alive": False},
                                {"alive": False}])
def test_second_lead_only_from_a_live_valid_radar_of_this_drive_and_a_live_planner(kw):
  # radarState from the drive before, invalid or dead, or the planner stopped: the second lead alone is not green
  assert_dim_white(rendered(lead_two=True, **kw))


@pytest.mark.parametrize("kw", [{"radar_this_drive": False}, {"radar_valid": False}, {"radar_alive": False}])
def test_first_lead_green_whatever_the_radar(kw):
  # the first lead (plan.hasLead) works as before, also with radarState unusable
  assert_green(rendered(has_lead=True, **kw))


def test_planner_stopped_no_green_with_both_leads():
  assert_dim_white(rendered(has_lead=True, lead_two=True, alive=False))


def test_green_does_not_stay():
  def lose_lead_two(sm):
    sm["radarState"].leadTwo.present = False

  def radar_dies(sm):
    sm.alive["radarState"] = False

  def radar_invalid(sm):
    sm.valid["radarState"] = False

  def planner_stops(sm):
    sm.alive["longitudinalPlan"] = False

  for lose in (lose_lead_two, radar_dies, radar_invalid, planner_stops):
    shown, after = render_steps(make_ui(lead_two=True), steps=(None, lose))
    assert_green(shown)
    assert_dim_white(after)


def test_second_lead_while_disengaged_and_on_the_accelerator():
  a = rendered(status=UIStatus.DISENGAGED, lead_two=True)
  assert a["car_green"] == pytest.approx(0.0, abs=1e-6)
  assert a["car"] > 0.0  # the static disengaged white (0.9 at the dimmed icon alpha), the same as without a lead
  assert a["car"] == pytest.approx(rendered(status=UIStatus.DISENGAGED)["car"], abs=COLOR_TOL)
  assert_green(rendered(status=UIStatus.OVERRIDE, lead_two=True))
