import raylib_nb as rl
from openpilot.common.filter_simple import FirstOrderFilter
from openpilot.kovapilot.config.longitudinal_personality import clamp_personality
from openpilot.selfdrive.ui.mici.onroad import DIMMED_ICON_ALPHA
# KOVA kova_gapgreen_1210 (janpoo 12/10 07:33 '크루즈가 active 상태일때는 콤마의 차간 거리의 막대를 초록색으로'): lit bars to green
# KOVA kova_gapgreen_1210 (janpoo 12/10 07:33 '크루즈가 active 상태일때는 콤마의 차간 거리의 막대를 초록색으로'): 켜진 칸 초록 섞기
from openpilot.selfdrive.ui.mici.onroad.status import StatusFade, lerp_color
from openpilot.selfdrive.ui.ui_state import ui_state, UIStatus
from openpilot.system.ui.lib.application import gui_app
from openpilot.system.ui.widgets import Widget

# KOVA kova_up10_1215 (janpoo 12/16 06:05 new branch on comma 1.0): comma 1.0 gives each widget its own StatusFade (rc 0.1) and drops
#  the shared status_fade; this indicator keeps one of its own here (same rc as comma's, stepped once per frame).
# KOVA kova_up10_1215: 순정 1.0 은 공용 status_fade 를 없애고 위젯마다 StatusFade(0.1) — 이 그림은 여기 하나(순정과 같은 0.1 s).
status_fade = StatusFade(0.1)

HIGHLIGHT_TIME = 2.5  # seconds
# every bar is the largest distance bar picture drawn slimmer (48x8, the green glow scaled the same 1.5x/3.15x),
# stacked at one pitch from the stock top bar below the lead car: three, or four on a car whose own cruise gap
# has four levels. 6 px between bars keeps it from looking crowded (janpoo 11/29).
# The stack is a trapezoid (janpoo 12/03): the last bar, next to the steering wheel, keeps the full 48 px, the first
# (farthest from the wheel) is half of it and the ones between narrow evenly; the green glow narrows the same. The
# whole stack sits 3 px higher than before, 13 px instead of 10 px above the wheel with four bars.
BAR_SIZE = (48, 8)  # the last bar
BAR_GREEN_SIZE = (72, 25)
BAR_FIRST_SCALE = 0.5  # first bar width / last bar width
BAR_TOP_Y = 119
BAR_PITCH = 14
BAR_Y = {levels: tuple(BAR_TOP_Y + BAR_PITCH * i for i in range(levels)) for levels in (3, 4)}


def _bar_scale(i: int, levels: int) -> float:
  return BAR_FIRST_SCALE + (1 - BAR_FIRST_SCALE) * i / (levels - 1)


BAR_WIDTHS = {levels: tuple(round(BAR_SIZE[0] * _bar_scale(i, levels)) for i in range(levels)) for levels in (3, 4)}
BAR_GREEN_WIDTHS = {levels: tuple(round(BAR_GREEN_SIZE[0] * _bar_scale(i, levels)) for i in range(levels)) for levels in (3, 4)}
# KOVA kova_gapgreen_1210 (janpoo 12/10 07:33 '크루즈가 active 상태일때는 콤마의 차간 거리의 막대를 초록색으로'): while cruise
#  is on the lit bars are this green: the deep green of the lead car picture car_green.png (its most saturated opaque
#  colour, also the steering wheel green)
# KOVA kova_gapgreen_1210 (janpoo 12/10 07:33 '크루즈가 active 상태일때는 콤마의 차간 거리의 막대를 초록색으로'): 크루즈가
#  켜지면 켜진 칸을 이 초록으로: 앞차 그림 car_green.png 의 진한 초록(불투명 칸 가운데 가장 진한 색, 핸들 초록과 같음)
BAR_WHITE = rl.Color(255, 255, 255, 255)
BAR_CRUISE_GREEN = rl.Color(0, 255, 64, 255)


class LongIndicator(Widget):
  def __init__(self):
    super().__init__()
    self._txt_lead_car = (self._texture('car', 35, 27), self._texture('car_green', 50, 42))
    # one bar picture for every level, never a smaller one stretched; narrower toward the first bar
    self._txt_distance = {levels: [(self._texture('distance_4', w, BAR_SIZE[1]), self._texture('distance_4_green', gw, BAR_GREEN_SIZE[1]))
                                   for w, gw in zip(BAR_WIDTHS[levels], BAR_GREEN_WIDTHS[levels], strict=True)]
                          for levels in (3, 4)}
    self._alpha_filter = FirstOrderFilter(0.0, 0.05, 1 / gui_app.target_fps)
    # crossfade between states, a white and a green filter per icon
    self._lead_car_filters = (FirstOrderFilter(0.0, 0.1, 1 / gui_app.target_fps), FirstOrderFilter(0.0, 0.1, 1 / gui_app.target_fps))
    self._distance_filters = [(FirstOrderFilter(0.0, 0.1, 1 / gui_app.target_fps), FirstOrderFilter(0.0, 0.1, 1 / gui_app.target_fps))
                              for _ in range(4)]
    self._personality: int | None = None
    self._personality_live = False  # KOVA kova_up10_1215 5부: the level above was read from this drive's selfdriveState
    self._personality_changed_time = -HIGHLIGHT_TIME
    self._should_draw = False
    # KOVA kova_up10_1215: comma 1.0 speed dial for cars without openpilot longitudinal (158555d9c, stock ACC) and its fade;
    #  the lead from the model renderer it is told (set_has_lead) is kept, our lead car reads the plan as before.
    # KOVA kova_up10_1215: 순정 1.0 의 순정 ACC 차 속도 다이얼(158555d9c) — 앞차 그림은 지금처럼 계획을 읽음.
    self._txt_speed_dial = self._texture('speed_dial', 56, 48)
    self._dial_alpha_filter = FirstOrderFilter(0.0, 0.05, 1 / gui_app.target_fps)
    self._has_lead = False

  @staticmethod
  def _texture(name: str, width: int, height: int) -> rl.Texture:
    return gui_app.texture(f'icons_mici/longitudinal/{name}.png', width, height, keep_aspect_ratio=False)

  def set_should_draw(self, should_draw: bool):
    self._should_draw = should_draw

  def set_has_lead(self, has_lead: bool):
    self._has_lead = has_lead

  def _render(self, rect: rl.Rectangle) -> None:
    # KOVA kova_up10_1215: the comma 1.0 speed dial without openpilot longitudinal. KOVA: 콤마 종방향이 아니면 순정 1.0 다이얼.
    dial_alpha = self._dial_alpha_filter.update(self._should_draw and not ui_state.has_longitudinal_control)
    if dial_alpha > 1e-2:
      dial_rect = rl.Rectangle(rect.x - 2, rect.y, rect.width, rect.height)
      self._draw_centered(self._txt_speed_dial, dial_rect, 120, (0.9 - (0.9 - DIMMED_ICON_ALPHA) * status_fade.weight(UIStatus.DISENGAGED)) * dial_alpha)

    # offroad shows the disengaged state
    # KOVA kova_up10_1215 5부 (janpoo 12/16 12:41:53 '2.'): comma 1.0 keeps this indicator through ignition (#39466 81d479c4d) - before
    #  selfdriveState of this drive it shows the remembered level as offroad (was: not drawn). KOVA: 순정 1.0 처럼 시동 직후에도 저장된 칸으로.
    if not ui_state.has_longitudinal_control:
      self._personality = None
      self._personality_changed_time = -HIGHLIGHT_TIME
      self._alpha_filter.x = 0.0
      return

    # grayed out while disengaged, with the lit bars at the dimmed icon alpha
    visible = self._should_draw
    dim = 1 - (1 - DIMMED_ICON_ALPHA / 0.9) * status_fade.weight(UIStatus.DISENGAGED)
    alpha = self._alpha_filter.update(visible) * dim
    self._draw_lead_car(rect, alpha)
    self._draw_distance_bars(rect, alpha, visible)

  def _draw_lead_car(self, rect: rl.Rectangle, alpha: float) -> None:
    sm = ui_state.sm
    plan = sm['longitudinalPlan']
    # green whenever a lead is tracked while engaged, whatever the plan source; also the second lead alone
    # (kova_lead2_1202, janpoo 12/02 decision 1 A: radarState leadTwo, the car about to be ahead that the planner
    # already slows for) from a live, valid radarState received this drive. A stopped planner shows no lead at all.
    radar_ok = (sm.alive['radarState'] and sm.valid['radarState'] and ui_state.started and
                ui_state.received_since_started('radarState'))
    has_lead = bool(sm.alive['longitudinalPlan'] and (plan.hasLead or (radar_ok and sm['radarState'].leadTwo.present)))
    white_f, green_f = self._lead_car_filters
    white_alpha = white_f.update(0.0 if has_lead else 0.35)
    green_alpha = green_f.update(float(has_lead))
    # static and filled in while disengaged, like the lit distance bars
    disengaged = status_fade.weight(UIStatus.DISENGAGED)
    white_alpha, green_alpha = white_alpha + (0.9 - white_alpha) * disengaged, green_alpha * (1 - disengaged)

    white, green = self._txt_lead_car
    self._draw_centered(white, rect, 100, white_alpha * alpha)
    self._draw_centered(green, rect, 100, green_alpha * alpha)

  def _draw_distance_bars(self, rect: rl.Rectangle, alpha: float, visible: bool) -> None:
    sm = ui_state.sm
    now = rl.get_time()
    live = ui_state.started and ui_state.received_since_started('selfdriveState')  # KOVA kova_up10_1215 5부: #39466 (was: ui_state.started)
    if live:
      personality = sm['selfdriveState'].personality.raw
      levels = 4 if sm['kovaSelfdriveState'].personalityLevels == 4 else 3  # KOVA kova_up10_1215 5부 B: sent just before selfdriveState
    else:
      personality, levels = ui_state.personality_param, ui_state.personality_levels_param
    personality = clamp_personality(personality, levels)
    # KOVA kova_up10_1215 5부: no highlight where the remembered level gives way to this drive's (#39466), as before when it was not drawn
    if self._personality is not None and personality != self._personality and live == self._personality_live:
      self._personality_changed_time = now
    self._personality, self._personality_live = personality, live
    # hold the highlight until the bars show
    if not visible and now - self._personality_changed_time < HIGHLIGHT_TIME:
      self._personality_changed_time = now
    highlight = now - self._personality_changed_time < HIGHLIGHT_TIME

    count = personality + 1
    # KOVA kova_gapgreen_1210 (janpoo 12/10 07:33 '크루즈가 active 상태일때는 콤마의 차간 거리의 막대를 초록색으로'): cruise
    #  on = this indicator not in its disengaged look (engaged, or overridden by gas or steering torque), by the same
    #  status weight as the dimming and the lead car, so the green fades in and out with them
    # KOVA kova_gapgreen_1210 (janpoo 12/10 07:33 '크루즈가 active 상태일때는 콤마의 차간 거리의 막대를 초록색으로'): 크루즈
    #  켬 = 이 그림이 꺼짐 모습이 아닐 때(켬, 악셀·핸들 힘 중), 흐림·앞차 아이콘과 같은 상태 무게라 초록도 같이 섞임
    cruise = 1 - status_fade.weight(UIStatus.DISENGAGED)
    bars = zip(BAR_Y[levels], self._txt_distance[levels], self._distance_filters[:levels], strict=True)
    for i, (y, (white, green), (active_f, green_f)) in enumerate(bars):
      active = active_f.update(float(i < count))
      green_alpha = green_f.update(float(highlight and i == count - 1))
      # KOVA kova_gapgreen_1210 (janpoo 12/10 07:33 '크루즈가 active 상태일때는 콤마의 차간 거리의 막대를 초록색으로'):
      #  the bar picture keeps its alpha, tinted green by its lit share while cruise is on (unlit bars stay the dim
      #  white); the glow of a changed level is drawn on top of it as before
      # KOVA kova_gapgreen_1210 (janpoo 12/10 07:33 '크루즈가 active 상태일때는 콤마의 차간 거리의 막대를 초록색으로'):
      #  막대 그림은 알파 그대로, 크루즈 켬이면 켜진 몫만큼 초록으로 물들임(꺼진 칸은 흐린 흰 그대로), 바뀐 칸 빛
      #  그림은 지금처럼 그 위에
      bar_alpha = (0.35 * (1 - active) + 0.9 * (active - green_alpha)) * alpha
      bar_color = lerp_color(BAR_WHITE, BAR_CRUISE_GREEN, cruise * active)
      bar_color.a = round(255 * bar_alpha)
      self._draw_centered(white, rect, y, bar_color)
      self._draw_centered(green, rect, y, green_alpha * alpha)

  # KOVA kova_gapgreen_1210 (janpoo 12/10 07:33 '크루즈가 active 상태일때는 콤마의 차간 거리의 막대를 초록색으로'): a colour
  #  in place of the alpha draws the picture tinted with it (a distance bar, white or green), a number is the alpha of
  #  the picture's own colour as before
  # KOVA kova_gapgreen_1210 (janpoo 12/10 07:33 '크루즈가 active 상태일때는 콤마의 차간 거리의 막대를 초록색으로'): 알파
  #  자리에 색을 주면 그 색으로 물들여 그림(간격 칸, 흰색·초록), 숫자면 지금처럼 그림 제 색의 알파
  @staticmethod
  def _draw_centered(texture: rl.Texture, rect: rl.Rectangle, y: float, alpha: float | rl.Color) -> None:
    pos = rl.Vector2(rect.x + (rect.width - texture.width) / 2, rect.y + y - texture.height / 2)
    color = alpha if isinstance(alpha, rl.Color) else rl.Color(255, 255, 255, round(255 * alpha))
    rl.draw_texture_ex(texture, pos, 0.0, 1.0, color)
