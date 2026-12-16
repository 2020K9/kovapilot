"""KOVA kova_up10_1215 5부 (janpoo 12/16 12:41:53 글 1582603651656978444 '2. 핸들과 초록간격은 우리 규칙 그대로 쓰고 다른 부분에 추가되거나
개선된게 있으면 반영해줘'): 순정 1.0 성향 글(mici onroad/hud_renderer.py, #39554·#39567)의 넷째 칸(moreRelaxed)은 우리 콤마 four 설정 화면
이름('more relaxed', mici layouts/settings/driving.py PERSONALITY_OPTIONS), 1~3칸은 순정 1.0 글 그대로(str(personality) 를 tr 로).
콤마 3/3X 는 1.0 에 성향 글이 없음(설정 이름 'Relaxed+'·ko '더 편안한' 은 그대로).

The comma 1.0 driving personality popup: our fourth level reads the comma four settings' name, the three comma levels keep comma
1.0's text. Through the real UIState status, HudRenderer._update_state and _draw_set_speed; the text is read back from _draw_text.
"""
import ast
import pathlib
from types import SimpleNamespace
from unittest.mock import patch

import pytest

import openpilot.cereal.messaging as messaging
from openpilot.cereal import log
from openpilot.kovapilot.display.personality_name import MORE_RELAXED, MORE_RELAXED_NAME, personality_text
from openpilot.selfdrive.ui.mici.onroad import hud_renderer, status
from openpilot.selfdrive.ui.ui_state import UIState

UI = pathlib.Path(hud_renderer.__file__).resolve().parents[2]  # openpilot/selfdrive/ui
FPS = hud_renderer.gui_app.target_fps
RECT = hud_renderer.rl.Rectangle(0, 0, 536, 240)
COMMA_LEVELS = ["aggressive", "standard", "relaxed"]


def assigned(path: pathlib.Path, name: str) -> ast.expr:
  """the value assigned to name at the top of a file (read, not imported)"""
  for node in ast.parse(path.read_text()).body:
    if isinstance(node, ast.Assign) and any(getattr(t, "id", None) == name for t in node.targets):
      return node.value
  raise AssertionError(f"{name} not in {path}")


def test_the_levels_in_a_message():
  assert list(log.LongitudinalPersonality.schema.enumerants) == COMMA_LEVELS + [MORE_RELAXED]


def test_fourth_level_is_the_comma_four_settings_name():
  options = ast.literal_eval(assigned(UI / "mici/layouts/settings/driving.py", "PERSONALITY_OPTIONS"))
  assert personality_text(MORE_RELAXED) == MORE_RELAXED_NAME == options[3] == "more relaxed"
  assert options[:3] == COMMA_LEVELS  # the comma four settings call the comma levels as their message names


@pytest.mark.parametrize("name", COMMA_LEVELS + [""])
def test_comma_levels_keep_comma_text(name):
  assert personality_text(name) == name


def test_comma_3x_has_no_popup_and_keeps_its_settings_name():
  assert "personality" not in (UI / "onroad/hud_renderer.py").read_text()
  buttons = assigned(UI / "layouts/settings/toggles.py", "PERSONALITY_BUTTONS")
  names = [call.args[0].value for call in ast.walk(buttons) if isinstance(call, ast.Call) and getattr(call.func, "id", None) == "tr"]
  assert names == ["Aggressive", "Standard", "Relaxed", "Relaxed+"]
  assert 'msgid "Relaxed+"\nmsgstr "더 편안한"' in (UI / "translations/app_ko.po").read_text()


class FakeSM:
  def __init__(self):
    self.msgs = {}
    self.frame = 1
    self.updated = {"selfdriveState": False}
    self.recv_frame = dict.fromkeys(("selfdriveState", "carState", "carControl", "kovaLongitudinalPlan"), 0)

  def __getitem__(self, name):
    return self.msgs[name]


def popup(level: int, frames: int = 30) -> list[str]:
  """the texts _draw_set_speed draws in the last frame, the personality changed to level in the second frame (engaged)"""
  ui = object.__new__(UIState)
  ui._initialize()
  ui.sm = FakeSM()
  ui.started = ui._started_prev = True
  ui._engaged_prev = False
  ui._started_frame = 0
  ui.is_metric = True
  now = [100.0]
  drawn: list[str] = []
  tex = SimpleNamespace(width=hud_renderer.WHEEL_SIZE, height=hud_renderer.WHEEL_SIZE)
  start = 0 if level == 1 else 1
  with patch.object(hud_renderer.gui_app, "texture", return_value=tex), patch.object(hud_renderer.gui_app, "font", return_value=None), \
       patch.object(hud_renderer, "TorqueBar"), patch.object(hud_renderer, "glow_highlight_texture", return_value=tex), \
       patch.object(hud_renderer, "ui_state", ui), patch.object(status, "ui_state", ui), \
       patch.object(hud_renderer.rl, "get_time", side_effect=lambda: now[0]), \
       patch.object(hud_renderer, "tr", side_effect=lambda text: f"tr:{text}"), \
       patch.object(hud_renderer, "_draw_text", side_effect=lambda font, text, *args: drawn.append(text)):
    hud = hud_renderer.HudRenderer()
    for i in range(frames):
      ss = messaging.new_message("selfdriveState").selfdriveState
      ss.enabled, ss.state, ss.personality = True, "enabled", start if i == 0 else level
      sm = ui.sm
      sm.frame += 1
      sm.msgs["selfdriveState"] = ss
      sm.msgs["carControl"] = SimpleNamespace(latActive=True)
      sm.msgs["carState"] = SimpleNamespace(vCruiseCluster=100.0, vEgoCluster=0.0, vEgo=25.0, steeringAngleDeg=0.0)
      sm.msgs["kovaLongitudinalPlan"] = SimpleNamespace(kovaLimitReason=0, kovaLimitTargetKph=0.0)  # the limit display's (none)
      sm.recv_frame = dict.fromkeys(sm.recv_frame, sm.frame)
      sm.updated["selfdriveState"] = True
      ui._update_status()
      now[0] += 1 / FPS
      drawn.clear()
      hud._update_state()
      hud._draw_set_speed(RECT)
  return drawn


@pytest.mark.parametrize("level, text", [(0, "aggressive"), (1, "standard"), (2, "relaxed"), (3, "more relaxed")])
def test_popup_text(level, text):
  # comma 1.0 draws tr(str(personality)) and tr("driving personality"); the fourth level by its settings name
  assert popup(level) == [f"tr:{text}", "tr:driving personality"]
