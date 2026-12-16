import math
import numpy as np
import raylib_nb as rl
from dataclasses import dataclass
# KOVA kova_lfamatch2_1209 (janpoo 12/09 20:23 '콤마가 제어중일때는 콤마 상태 값이랑 맞추면되', 20:35 정차 A): state for the wheel
# KOVA kova_lfamatch2_1209 (janpoo 12/09 20:23 '콤마가 제어중일때는 콤마 상태 값이랑 맞추면되', 20:35 정차 A): 핸들 색에 씀
from openpilot.cereal import log
from openpilot.common.constants import CV
from openpilot.selfdrive.ui.mici.onroad import DIMMED_ICON_ALPHA, glow_highlight_texture
from openpilot.selfdrive.ui.mici.onroad.confidence_ball import SHADOW_ALPHA, SHADOW_OFFSET, SHADOW_SIGMA
from openpilot.selfdrive.ui.mici.onroad.status import StatusFade, lerp_color
from openpilot.selfdrive.ui.mici.onroad.torque_bar import TorqueBar
from openpilot.selfdrive.ui.ui_state import ui_state, UIStatus, ChestnutState
from openpilot.kovapilot.display.limit_hud import LimitHud, ink  # KOVA kova_limithudimpl_1211: 제한 동안 설정 속도 옆 목표·까닭 · kova_limithudfix_1211
from openpilot.kovapilot.display.section_hud import SectionHud  # KOVA kova_sectionavgimpl_1213: 구간 평균 한 줄(보기만)
from openpilot.kovapilot.display.personality_name import personality_text  # KOVA kova_up10_1215 5부: 성향 글 넷째 칸 = 설정 이름
from openpilot.system.ui.lib.application import gui_app, FontWeight
from openpilot.system.ui.lib.multilang import tr
from openpilot.system.ui.lib.text_measure import measure_text_cached
from openpilot.system.ui.widgets import Widget
from openpilot.common.filter_simple import FirstOrderFilter


# Constants
SET_SPEED_NA = 255
KM_TO_MILE = 0.621371
CRUISE_DISABLED_CHAR = '–'

SET_SPEED_PERSISTENCE = 2.5  # seconds
WHEEL_SIZE = 52
WHEEL_WHITE = rl.Color(255, 255, 255, 255)
WHEEL_GREEN = rl.Color(0, 255, 64, 255)
WHEEL_ORANGE = rl.Color(255, 115, 0, 255)


# KOVA kova_lfamatch2_1209 (janpoo 12/09 20:23 '콤마가 제어중일때는 콤마 상태 값이랑 맞추면되', 20:35 정차 A): green = openpilot steers
#  (carControl.latActive), not in preEnabled
# KOVA kova_lfamatch2_1209 (janpoo 12/09 20:23 '콤마가 제어중일때는 콤마 상태 값이랑 맞추면되', 20:35 정차 A): 초록 = 콤마 조향
#  (carControl.latActive), preEnabled 는 아님
def kova_wheel_steers(lat_active: bool, state) -> bool:
  return bool(lat_active) and state != log.SelfdriveState.OpenpilotState.preEnabled


# KOVA kova_lfamatch2_1209 (janpoo 12/09 20:23 '콤마가 제어중일때는 콤마 상태 값이랑 맞추면되', 20:35 정차 A): colors per status
#  for status_fade. OVERRIDE/DISENGAGED: orange (steerRequired) first as before, then green while steering, else white.
#  ENGAGED: green while steering (also with steerRequired, as before), else white, orange on steerRequired.
# KOVA kova_lfamatch2_1209 (janpoo 12/09 20:23 '콤마가 제어중일때는 콤마 상태 값이랑 맞추면되', 20:35 정차 A): 상태마다 색
#  (status_fade 용). OVERRIDE/DISENGAGED: 지금처럼 주황(steerRequired) 먼저, 그다음 조향 중 초록, 아니면 흰색.
#  ENGAGED: 조향 중 초록(지금처럼 steerRequired 여도), 아니면 흰색, steerRequired 면 주황.
def kova_wheel_colors(critical: float, steers: float) -> dict[UIStatus, rl.Color]:
  others = lerp_color(lerp_color(WHEEL_WHITE, WHEEL_GREEN, steers), WHEEL_ORANGE, critical)
  engaged = lerp_color(lerp_color(WHEEL_WHITE, WHEEL_ORANGE, critical), WHEEL_GREEN, steers)
  return {UIStatus.ENGAGED: engaged, UIStatus.OVERRIDE: others, UIStatus.DISENGAGED: others}


# KOVA kova_up10_1215 (janpoo 12/16 06:05 new branch on comma 1.0): comma 1.0 gives each renderer its own StatusFade (rc 0.1) and drops the
#  shared status_fade; our wheel colours use this one (same rc as comma's, stepped once per frame).
# KOVA kova_up10_1215: 순정 1.0 은 공용 status_fade 를 없앰 — 우리 핸들 색은 여기 하나(순정과 같은 0.1 s).
status_fade = StatusFade(0.1)


@dataclass(frozen=True)
class FontSizes:
  current_speed: int = 176
  speed_unit: int = 66
  max_speed: int = 36
  set_speed: int = 112
  personality: int = 72


@dataclass(frozen=True)
class Colors:
  WHITE = rl.WHITE
  WHITE_TRANSLUCENT = rl.Color(255, 255, 255, 200)


FONT_SIZES = FontSizes()
COLORS = Colors()
SHADOW_PAD = 3 * SHADOW_SIGMA
_text_shadows: dict[tuple, np.ndarray] = {}


def _text_shadow(font: rl.Font, text: str, size: int, clip: rl.Rectangle) -> np.ndarray:
  """Blurred alpha of the text at 1x, outside the text. Read back from the screen, which is then restored"""
  rl.cpu.target_raylib()
  screen = rl.cpu.screen()
  k = screen.shape[1] // gui_app.width
  text_size = measure_text_cached(font, text, size)
  w, h = min(int(text_size.x) + 1, gui_app.width), min(int(text_size.y) + 1, gui_app.height)
  region = screen[screen.shape[0] - h * k:, :w * k]
  saved = region.copy()
  region[:] = 0
  rl.begin_scissor_mode(0, 0, w, h)
  rl.draw_text_ex(font, text, rl.Vector2(0, 0), size, 0, rl.WHITE)
  rl.cpu.target_raylib()
  rl.begin_scissor_mode(int(clip.x), int(clip.y), int(clip.width), int(clip.height))
  alpha = np.pad(region[::-1, :, 0].reshape(h, k, w, k).mean(axis=(1, 3)) / 255, SHADOW_PAD)
  region[:] = saved

  ys, xs = (np.arange(n) for n in alpha.shape)
  shadow = np.exp(-np.subtract.outer(ys, ys) ** 2 / (2 * SHADOW_SIGMA ** 2)) @ alpha @ np.exp(-np.subtract.outer(xs, xs) ** 2 / (2 * SHADOW_SIGMA ** 2))
  shadow *= (1 - np.roll(alpha, -SHADOW_OFFSET, axis=0)) / (2 * math.pi * SHADOW_SIGMA ** 2)
  return np.ascontiguousarray(np.rint(255 * shadow), dtype=np.uint8)


def _draw_text(font: rl.Font, text: str, pos: rl.Vector2, size: int, alpha: float, clip: rl.Rectangle) -> None:
  key = (font.texture.id, text, size)
  if key not in _text_shadows:
    _text_shadows[key] = _text_shadow(font, text, size, clip)
  shadow = _text_shadows[key]
  h, w = shadow.shape
  rl.cpu.target_raylib()
  rl.cpu.blit(shadow, w, h, w, True, rl.Rectangle(0, 0, w, h), rl.Rectangle(pos.x - SHADOW_PAD, pos.y - SHADOW_PAD + SHADOW_OFFSET, w, h),
              rl.Vector2(0, 0), 0.0, rl.Color(0, 0, 0, int(255 * SHADOW_ALPHA * alpha)), True)
  rl.draw_text_ex(font, text, pos, size, 0, rl.Color(255, 255, 255, int(255 * 0.9 * alpha)))


class HudRenderer(Widget):
  def __init__(self):
    super().__init__()
    """Initialize the HUD renderer."""
    self.is_cruise_set: bool = False
    self.is_cruise_available: bool = True
    self.set_speed: float = SET_SPEED_NA
    self._set_speed_changed_time: float = 0
    self._personality = ''
    self._show_personality = False
    self.speed: float = 0.0
    self.v_ego_cluster_seen: bool = False
    self._engaged: bool = False
    self._chestnut_fade_time: float = 0

    self._can_draw_top_icons = True
    self._show_wheel_critical = False

    self._font_bold: rl.Font = gui_app.font(FontWeight.BOLD)
    self._font_medium: rl.Font = gui_app.font(FontWeight.MEDIUM)
    self._font_semi_bold: rl.Font = gui_app.font(FontWeight.SEMI_BOLD)
    self._font_display: rl.Font = gui_app.font(FontWeight.DISPLAY)

    self._torque_bar = TorqueBar()

    self._txt_wheel: rl.Texture = gui_app.texture('icons_mici/wheel.png', WHEEL_SIZE, WHEEL_SIZE)
    self._txt_wheel_highlight = glow_highlight_texture('icons_mici/wheel.png', WHEEL_SIZE)
    self._txt_chestnut: rl.Texture = gui_app.texture('icons_mici/chestnut.png', 48, 36)
    self._txt_chestnut_green: rl.Texture = gui_app.texture('icons_mici/chestnut_green.png', 48, 36)
    self._txt_chestnut_orange: rl.Texture = gui_app.texture('icons_mici/chestnut_orange.png', 61, 36)
    self._chestnut_icon: rl.Texture | None = None
    self._status = StatusFade(0.1)
    self._wheel_critical_filter = FirstOrderFilter(0, 0.1, 1 / gui_app.target_fps)
    self._wheel_angle_filter = FirstOrderFilter(0, 0.1, 1 / gui_app.target_fps)
    # KOVA kova_up10_1215: always-on steering and our green fade like comma 1.0's critical filter (0.1 s, was STATUS_FADE_RC 0.25 s)
    # KOVA kova_up10_1215: 항시 조향·우리 초록도 순정 1.0 처럼 0.1 s(전 0.25 s)
    self._wheel_lateral_only_filter = FirstOrderFilter(0, 0.1, 1 / gui_app.target_fps)
    self._kova_wheel_steers_filter = FirstOrderFilter(0, 0.1, 1 / gui_app.target_fps)

    self._set_speed_alpha_filter = FirstOrderFilter(0.0, 0.1, 1 / gui_app.target_fps)
    self._set_speed_alpha = 0.0
    self._personality_alpha_filter = FirstOrderFilter(0.0, 0.1, 1 / gui_app.target_fps)
    self._chestnut_alpha_filter = FirstOrderFilter(0.0, 0.1, 1 / gui_app.target_fps)
    self._kova_limit = LimitHud()  # KOVA kova_limithudimpl_1211
    self._kova_section = SectionHud()  # KOVA kova_sectionavgimpl_1213

  def set_wheel_critical_icon(self, critical: bool):
    """Set the wheel icon to critical or normal state."""
    self._show_wheel_critical = critical

  def set_torque_bar_hidden(self, hidden: bool):
    self._torque_bar.set_hidden(hidden)

  def set_can_draw_top_icons(self, can_draw_top_icons: bool):
    """Set whether to draw the top part of the HUD."""
    self._can_draw_top_icons = can_draw_top_icons

  def drawing_top_icons(self) -> bool:
    # whether we're drawing any top icons currently
    return bool(self._set_speed_alpha > 1e-2)

  def _update_state(self) -> None:
    """Update HUD state based on car state and controls state."""
    sm = ui_state.sm
    # KOVA kova_up10_1215 5부 (janpoo 12/16 12:41:53 '2.'): the comma 1.0 popup names our fourth level as the comma four settings do
    # ('more relaxed', kovapilot/display/personality_name.py), the comma levels as comma 1.0. KOVA: 넷째 칸 = 설정 화면 이름, 1~3칸은 1.0 그대로.
    personality = personality_text(str(sm['selfdriveState'].personality)) if ui_state.received_since_started("selfdriveState") else ''
    if self._personality and personality != self._personality:
      self._set_speed_changed_time = rl.get_time()
      self._show_personality = True
    self._personality = personality
    if not ui_state.received_since_started("carState"):
      self.is_cruise_set = False
      self.set_speed = SET_SPEED_NA
      self.speed = 0.0
      return

    car_state = sm['carState']

    set_speed = car_state.vCruiseCluster
    engaged = sm['selfdriveState'].enabled
    if (set_speed != self.set_speed and engaged) or (engaged and not self._engaged):
      self._set_speed_changed_time = rl.get_time()
      self._show_personality = False
    if self._engaged and not engaged:
      self._set_speed_changed_time = 0
    if engaged != self._engaged:
      self._chestnut_fade_time = rl.get_time() if engaged else 0
    self._engaged = engaged
    self.set_speed = set_speed
    self.is_cruise_set = 0 < self.set_speed < SET_SPEED_NA
    self.is_cruise_available = self.set_speed != -1

    v_ego_cluster = car_state.vEgoCluster
    self.v_ego_cluster_seen = self.v_ego_cluster_seen or v_ego_cluster != 0.0
    v_ego = v_ego_cluster if self.v_ego_cluster_seen else car_state.vEgo
    speed_conversion = CV.MS_TO_KPH if ui_state.is_metric else CV.MS_TO_MPH
    self.speed = max(0.0, v_ego * speed_conversion)

  def _render(self, rect: rl.Rectangle) -> None:
    """Render HUD elements to the screen."""

    self._torque_bar.render(rect)

    if self.is_cruise_set:
      self._draw_set_speed(rect)
    # KOVA kova_limithudimpl_1211 (janpoo 12/11 08:15:59 '4.', 09:13:08 '3. A'): the comma target and its reason right of the set speed
    # while a deceleration target or the road limit holds it, the set speed shown with it (kova_limithudfix_1211, _draw_set_speed);
    # not under an alert. KOVA: 제한 동안 설정 속도 옆에 목표·까닭(설정 속도도 같이 보임 — kova_limithudfix_1211 · 알림 밑은 아님).
    if self._can_draw_top_icons:
      self._kova_limit.draw_mici(rect, ui_state)
      # KOVA kova_sectionavgimpl_1213 (janpoo 12/13 10:05:12 '7.B'): the section zone average right of the limit display's place
      # (kova_sectionfix_1214, janpoo 12/14 00:42:17), the target dim (stage 1 shown only). KOVA: 구간 평균·남은 거리·목표(흐리게) — 제한 표시 자리 오른쪽.
      self._kova_section.draw_mici(rect, ui_state, self._kova_limit)

    self._draw_model_source(rect)

  # KOVA kova_limithudfix_1211 (janpoo 12/11 12:33:49 '... 원래 위치에 보여도 괜찮어', 12:34:29 '굳이 새로 만들지 않고 같이 속도 표시
  # 코드를 같이 써도 된다는 뜻이야'): the clock page calls this page's own top left drawing as _render does — _update_state,
  # _draw_set_speed and the limit display (same place, size and times). Returns their ink: the clock hides under it, route guidance
  # goes below it. KOVA: 시계 화면이 운전 화면 왼쪽 위 그리기를 그대로 부름(같은 자리·크기·때) — 그린 글자 자리(잉크)를 줌.
  def render_clock_top(self, rect: rl.Rectangle) -> list[rl.Rectangle]:
    self._update_state()
    boxes = []
    if self.is_cruise_set:
      self._draw_set_speed(rect)
      if self._set_speed_alpha >= 1e-2:  # the number and MAX where _draw_set_speed puts them
        text = str(round(self.set_speed * (1.0 if ui_state.is_metric else KM_TO_MILE)))
        boxes = [ink(rect.x + 17, rect.y - 4, measure_text_cached(self._font_display, text, FONT_SIZES.set_speed).x, FONT_SIZES.set_speed),
                 ink(rect.x + 25, rect.y + 109, measure_text_cached(self._font_semi_bold, tr("MAX"), FONT_SIZES.max_speed).x, FONT_SIZES.max_speed)]
    # KOVA kova_sectionfix_1214 (janpoo 12/14 00:05:17 'c.A', 00:19:27 'd.A'): the section line too, where _render draws it, its box with
    # theirs. KOVA: 시계 화면에도 구간 한 줄(운전 화면과 같은 자리) — 그 상자도 줌(겹칠 때만 시계 숨김·길 안내는 그 밑·알림 동안 0).
    # kova_sectionfix_1214_p2 (janpoo 12/14 05:27:32 'f. 그냥 목표속도 제한 속도가 보일 때 같이 보여주면되'): only in a frame that draws the
    # set speed number or the limit display, kovaNavigation read every frame. KOVA: 설정 속도 숫자·제한 표시가 그려지는 장에만(ⓕ, 받기는 장마다).
    if not self._can_draw_top_icons:
      return boxes
    boxes += self._kova_limit.draw_mici(rect, ui_state)
    return boxes + self._kova_section.draw_mici(rect, ui_state, self._kova_limit, bool(boxes))

  def render_steering_wheel(self, rect: rl.Rectangle) -> None:
    """Draw the steering wheel centered at the bottom of rect, after render() has updated state."""
    self._draw_steering_wheel(rect)

  def _draw_model_source(self, rect: rl.Rectangle) -> None:
    loading = ui_state.chestnut_state == ChestnutState.LOADING
    if loading:
      icon = self._txt_chestnut
      opacity = 0.35 + 0.65 * (0.5 - 0.5 * math.cos(rl.get_time() * 6.0))
    elif ui_state.chestnut_state in (ChestnutState.UNCOMPILED, ChestnutState.FAILED):
      icon = self._txt_chestnut_orange
      opacity = 1.0
    elif ui_state.chestnut_state == ChestnutState.ACTIVE:
      icon = self._txt_chestnut_green
      opacity = 1.0
    else:
      return

    if icon is not self._chestnut_icon:
      self._chestnut_fade_time = rl.get_time()
      self._chestnut_icon = icon
    visible = loading or rl.get_time() - self._chestnut_fade_time < SET_SPEED_PERSISTENCE
    alpha = self._chestnut_alpha_filter.update(visible)
    if alpha < 1e-2:
      return

    pos = rl.Vector2(rect.x + 14, rect.y + rect.height - 10 - icon.height)
    rl.draw_texture_ex(icon, pos, 0.0, 1.0, rl.Color(255, 255, 255, int(255 * opacity * alpha)))

  def _draw_steering_wheel(self, rect: rl.Rectangle) -> None:
    # The wheel is the source of truth for engagement: green if and only if openpilot steers
    # (engaged, or always-on steering while not engaged). Otherwise it's grayed out,
    # except for steerRequired alerts which show it orange.
    critical = self._wheel_critical_filter.update(self._show_wheel_critical)
    lateral_only = self._wheel_lateral_only_filter.update(ui_state.lateral_only) * (1 - critical)
    # KOVA kova_lfamatch2_1209 (janpoo 12/09 20:23 '콤마가 제어중일때는 콤마 상태 값이랑 맞추면되', 20:35 정차 A): green while openpilot steers,
    #  also with gas or driver torque (overriding) and the 0.3 s override hold, gray when it pauses (stopped). Glow and dimming as before
    # KOVA kova_lfamatch2_1209 (janpoo 12/09 20:23 '콤마가 제어중일때는 콤마 상태 값이랑 맞추면되', 20:35 정차 A): 콤마가 조향하면 초록
    #  (악셀·핸들 힘(overriding)·override 끝 0.3 s 붙잡기 때도), 쉬면(정차) 회색. 빛남·흐림은 그대로
    steers = (ui_state.started and ui_state.received_since_started('carControl') and
              kova_wheel_steers(ui_state.sm['carControl'].latActive, ui_state.sm['selfdriveState'].state))
    wheel_color = status_fade.color(kova_wheel_colors(critical, self._kova_wheel_steers_filter.update(steers)))
    # KOVA kova_up10_1215: comma 1.0 highlight (glow_highlight_texture) shows with this, also for always-on steering. KOVA: 순정 1.0 하이라이트.
    engaged = max(status_fade.weight(UIStatus.ENGAGED), lateral_only)
    wheel_txt = self._txt_wheel

    # pos
    pos_x = int(rect.x + rect.width / 2)
    pos_y = int(rect.y + rect.height - 10 - wheel_txt.height / 2)
    # ease between the live angle and rest on ignition changes; carState keeps its last angle once stopped
    rotation = -ui_state.sm['carState'].steeringAngleDeg * self._wheel_angle_filter.update(ui_state.started and ui_state.received_since_started('carState'))

    alpha = 255 * (1 - (1 - DIMMED_ICON_ALPHA) * status_fade.weight(UIStatus.DISENGAGED) * (1 - critical) * (1 - lateral_only))
    rl.draw_texture_pro(wheel_txt, rl.Rectangle(0, 0, wheel_txt.width, wheel_txt.height),
                        rl.Rectangle(pos_x, pos_y, wheel_txt.width, wheel_txt.height),
                        rl.Vector2(wheel_txt.width / 2, wheel_txt.height / 2), rotation, rl.Color(wheel_color.r, wheel_color.g, wheel_color.b, int(alpha)))
    rl.draw_texture_pro(self._txt_wheel_highlight, rl.Rectangle(0, 0, wheel_txt.width, wheel_txt.height),
                        rl.Rectangle(pos_x, pos_y, wheel_txt.width, wheel_txt.height),
                        rl.Vector2(wheel_txt.width / 2, wheel_txt.height / 2), rotation, rl.Color(255, 255, 255, int(alpha * engaged)))

  def _draw_set_speed(self, rect: rl.Rectangle) -> None:
    """Draw the MAX speed indicator box."""
    # KOVA kova_limithudfix_1211 (janpoo 12/11 12:52:45 '제한 속도가 보일 때 크루즈 속도도 같이 표시해줘'): also while the limit display
    # shows (LimitHud.shown, its 2 s tail included), not only 2.5 s after a change; when that ends it fades out as before.
    # KOVA: 제한 표시가 보이는 동안(끝나고 2초 포함)에도 설정 속도 보임 — 꺼지면 전처럼(바뀐 뒤 2.5초·알파 필터) 사라짐.
    # KOVA kova_up10_1215: the comma 1.0 personality popup (#39567) keeps its 2.5 s after a change. KOVA: 순정 1.0 성향 글은 바뀐 뒤 2.5초.
    recent = 0 < rl.get_time() - self._set_speed_changed_time < SET_SPEED_PERSISTENCE
    shown = recent or self._kova_limit.shown(ui_state) is not None
    engaged = 1 - self._status.weight(UIStatus.DISENGAGED)
    alpha = self._set_speed_alpha_filter.update(shown and self._can_draw_top_icons and not (recent and self._show_personality)) * engaged
    personality_alpha = self._personality_alpha_filter.update(recent and self._can_draw_top_icons and self._show_personality)
    self._set_speed_alpha = max(alpha, personality_alpha)

    if personality_alpha > 1e-2:
      _draw_text(self._font_bold, tr(self._personality), rl.Vector2(rect.x + 17, rect.y + 6), FONT_SIZES.personality, personality_alpha, rect)
      _draw_text(self._font_semi_bold, tr("driving personality"), rl.Vector2(rect.x + 17, rect.y + 88), FONT_SIZES.max_speed, personality_alpha, rect)
    if alpha < 1e-2:
      return

    x = rect.x
    y = rect.y

    set_speed = self.set_speed
    if self.is_cruise_set and not ui_state.is_metric:
      set_speed *= KM_TO_MILE

    set_speed_text = CRUISE_DISABLED_CHAR if not self.is_cruise_set else str(round(set_speed))
    _draw_text(self._font_display, set_speed_text, rl.Vector2(x + 13 + 4, y + 3 - 8 - 3 + 4), FONT_SIZES.set_speed, alpha, rect)
    _draw_text(self._font_semi_bold, tr("MAX"), rl.Vector2(x + 25, y + FONT_SIZES.set_speed - 7 + 4), FONT_SIZES.max_speed, alpha, rect)

  def _draw_current_speed(self, rect: rl.Rectangle) -> None:
    """Draw the current vehicle speed and unit."""
    speed_text = str(round(self.speed))
    speed_text_size = measure_text_cached(self._font_bold, speed_text, FONT_SIZES.current_speed)
    speed_pos = rl.Vector2(rect.x + rect.width / 2 - speed_text_size.x / 2, 180 - speed_text_size.y / 2)
    rl.draw_text_ex(self._font_bold, speed_text, speed_pos, FONT_SIZES.current_speed, 0, COLORS.WHITE)

    unit_text = tr("km/h") if ui_state.is_metric else tr("mph")
    unit_text_size = measure_text_cached(self._font_medium, unit_text, FONT_SIZES.speed_unit)
    unit_pos = rl.Vector2(rect.x + rect.width / 2 - unit_text_size.x / 2, 290 - unit_text_size.y / 2)
    rl.draw_text_ex(self._font_medium, unit_text, unit_pos, FONT_SIZES.speed_unit, 0, COLORS.WHITE_TRANSLUCENT)
