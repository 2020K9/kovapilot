"""KOVA kova_up10_1215 6부 (janpoo 12/16 16:40:36 글 1582663726828494930 '1. B 2. B 3. A' — RESULT5 8절 ② B '1.0 설정 설명 글을 우리 동작대로'):
주행 성향 설명 글(콤마 four 설정 길게 누름 카드 · 콤마 3/3X 설정 글 · 3X 한국어)이 우리 네 칸 동작대로 — 표준·공격적 글은 1.0 그대로,
편안(1.0 '표준과 같은 간격, 더 부드러운 가속' → 표준보다 멀리, 더 부드러운 가속)과 넷째 칸(1.0 에 없음 — 가장 멀리, 가장 부드러운 가속)만.
네 칸 이름은 그대로(콤마 four 'more relaxed' · 3X 'Relaxed+'·'더 편안한'). 글이 말하는 차례(가깝게 < 표준 < 멀리 < 가장 멀리 · 더 센 가속·
제동 > 표준 > 부드러운 > 가장 부드러운)를 계획기 숫자(앞차 간격 초·빈 길 올림·크루즈 가속 상한·감속·출발 상한)로 잼 — 그 숫자가
바뀌면(예: 1.0 간격 1.45초·AccelBoost 를 켜면) 이 시험이 글을 다시 보게 함. 콤마 four 카드는 한 줄 = 한 장(1.0 편안 줄은 두 장으로 갈렸음).

The driving personality description: comma four settings (long press cards), comma 3/3X settings and its Korean, by what our four
levels do; the levels' order the text tells is checked on the planner's numbers.
"""
import ast
import pathlib

from openpilot.cereal import log
from openpilot.kovapilot.config import personality_weights as pw
from openpilot.kovapilot.config import upstream_v10
from openpilot.kovapilot.longitudinal import free_accel
from openpilot.kovapilot.tests.test_clock_view import app  # noqa: F401 (the fixture)
from openpilot.kovapilot.tests.test_section_fix_1214 import headless
from openpilot.selfdrive.controls.lib.longitudinal_mpc_lib.long_mpc import get_T_FOLLOW
from openpilot.selfdrive.ui.layouts.settings import toggles
from openpilot.system.ui.lib.multilang import TRANSLATIONS_DIR, load_translations

P = log.LongitudinalPersonality
LEVELS = (P.aggressive, P.standard, P.relaxed, P.moreRelaxed)
UI = pathlib.Path(toggles.__file__).resolve().parents[2]  # openpilot/selfdrive/ui
KPH = 1 / 3.6

# comma four (mici layouts/settings/driving.py): one card per line
COMMA_10_LINES = ["Standard is recommended.", "Aggressive follows closer, with firmer gas and braking.",
                  "Relaxed follows at the same distance as Standard, with gentler acceleration.",
                  "Use the steering wheel distance button on supported cars."]
LINES = ["Standard is recommended.", "Aggressive follows closer, with firmer gas and braking.",
         "Relaxed follows farther back than Standard, with gentler acceleration.",
         "More relaxed follows farthest back, with the gentlest acceleration.",
         "Use the steering wheel distance button on supported cars."]
# comma 3/3X (layouts/settings/toggles.py) and its Korean (translations/app_ko.po; comma 1.0 has no Korean for it)
EN = ("Standard is recommended. Aggressive follows closer, with firmer gas and braking. Relaxed follows farther back than Standard, " +
      "with gentler acceleration. Relaxed+ (cars with four distance steps) follows farthest back, with the gentlest acceleration. " +
      "On supported cars, you can cycle through these personalities with your steering wheel distance button.")
KO = ("표준을 사용하세요. 공격적은 차간 거리를 더 가까이 두고 가속과 제동이 더 확실합니다. 편안한은 표준보다 차간 거리를 더 두고 " +
      "가속이 더 완만합니다. 더 편안한(차간 거리 설정 4개 차량)은 차간 거리를 최대로 두고 가속이 가장 완만합니다. " +
      "지원되는 차량에서는 스티어링의 차간 거리 스위치로 주행 성향을 변경할 수 있습니다.")
# the UI's Korean font is a subset (selfdrive/assets/fonts/NotoSansCJKkr-Regular.otf, 272 Hangul syllables): the text uses only those
# (no 권·앞·따·멀·떨·럽·휠·튼… — they draw as '?').
KO_FONT = UI.parents[0] / "assets/fonts/NotoSansCJKkr-Regular.otf"


def joined(expr: ast.expr) -> str:
  """a string literal or a + of them"""
  if isinstance(expr, ast.Constant) and isinstance(expr.value, str):
    return expr.value
  assert isinstance(expr, ast.BinOp) and isinstance(expr.op, ast.Add), ast.dump(expr)
  return joined(expr.left) + joined(expr.right)


def mici_description() -> str:
  """description= of the driving personality toggle in the comma four settings (read, not imported)"""
  for node in ast.walk(ast.parse((UI / "mici/layouts/settings/driving.py").read_text())):
    if isinstance(node, ast.Call) and getattr(node.func, "id", None) == "BigMultiParamToggle" and node.args and \
       getattr(node.args[0], "value", None) == "driving personality":
      return joined(next(k.value for k in node.keywords if k.arg == "description"))
  raise AssertionError("no driving personality toggle")


def test_comma_four_lines_relaxed_and_the_fourth_by_our_levels():
  lines = mici_description().split("\n")
  assert lines == LINES
  kept = [line for line in COMMA_10_LINES if line in lines]
  assert kept == [COMMA_10_LINES[0], COMMA_10_LINES[1], COMMA_10_LINES[3]]  # standard, aggressive and the button line as comma 1.0


def test_comma_3x_text_and_its_korean():
  assert toggles.DESCRIPTIONS["LongitudinalPersonality"] == EN
  translations, _ = load_translations(TRANSLATIONS_DIR.joinpath("app_ko.po"))
  assert translations[EN] == KO
  assert f'msgid "{EN}"\nmsgstr ""' in TRANSLATIONS_DIR.joinpath("app.pot").read_text()
  assert {translations[name] for name in ("Aggressive", "Standard", "Relaxed", "Relaxed+")} == {"공격적", "표준", "편안한", "더 편안한"}
  assert all(name in KO for name in ("공격적", "표준", "편안한", "더 편안한"))  # the Korean text names the levels as the buttons


def test_the_korean_text_has_only_letters_of_the_ui_font():
  from fontTools.ttLib import TTFont
  cmap = TTFont(KO_FONT).getBestCmap()
  assert [ch for ch in KO if not ch.isspace() and ord(ch) not in cmap] == []


def test_what_the_text_says_is_what_the_levels_do():
  # 'closer' < standard < 'farther back' < 'farthest back': the following time (1.25 / 1.45 / 1.75 / 2.0 s)
  gaps = [get_T_FOLLOW(level) for level in LEVELS]
  assert gaps == sorted(gaps) and len(set(gaps)) == 4
  assert not upstream_v10.GAP_RELAXED_145 and not upstream_v10.ACCEL_BOOST  # comma's 'same distance as Standard' and AccelBoost off
  # 'firmer gas' > standard > 'gentler' > 'the gentlest': the clear road raise (1.0 / 0.7 / 0.55 / 0.45 m/s^2), the cruise
  # acceleration cap at 100 km/h (2.0 / 2.0 / 1.1 / 0.9) and the launch cap (2.0 / 2.0 / 1.6 / 1.3)
  raises = [free_accel.raise_accel(level) for level in LEVELS]
  assert raises == sorted(raises, reverse=True) and len(set(raises)) == 4
  caps = [pw.cruise_accel_limits(level, 100 * KPH)[1] for level in LEVELS]
  launch = [pw.LAUNCH_PROFILE[level].accel_cap for level in LEVELS]
  assert caps[0] >= caps[1] > caps[2] > caps[3] and launch[0] >= launch[1] > launch[2] > launch[3]
  # 'firmer braking' on aggressive: slowing to a lower set speed (-0.8 / -0.5 / -0.4 / -0.3 m/s^2) and the quickest lead response
  decel = [pw.cruise_accel_limits(level, 100 * KPH)[0] for level in LEVELS]
  assert decel == sorted(decel) and pw.mpc_jerk_factor(P.aggressive) < pw.mpc_jerk_factor(P.standard)


@headless
def test_comma_four_one_card_a_line(app):  # noqa: F811
  # comma 1.0's relaxed line took two cards ('... with gentler' / 'acceleration.'); each line one card now
  from openpilot.selfdrive.ui.mici.widgets.dialog import SettingDescriptionDialog
  cards = [card._sub_label.text for card in list(SettingDescriptionDialog("driving personality", mici_description())._scroller._items)[1:]]
  assert cards == LINES
  before = [card._sub_label.text for card in list(SettingDescriptionDialog("driving personality", "\n".join(COMMA_10_LINES))._scroller._items)[1:]]
  assert len(before) == 5 and before[3] == "acceleration."
