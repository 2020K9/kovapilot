"""KOVA kova_lfagreen3_1208 (janpoo 12/08 13:10, 13:21, 13:22, 13:33, 13:37, 14:27 '해', decisions 1-3 A): the setting
steering.stock_lfa_green (stock LFA green while openpilot steers, the carrot form, default off): its definition, condition,
off value row, the panda flag from the next start and its place in the steering group.
KOVA kova_lfagreen3_1208: 콤마 조향 중 순정 LFA 켜기 설정 새 시험(정의·조건·끔 값 링크 줄·다음 시동 비트·자리 108)."""
from pathlib import Path

from opendbc.car.hyundai.values import HyundaiFlags
from opendbc.car.structs import car
from opendbc.safety import ALTERNATIVE_EXPERIENCE

# kova_paramstree2_1208 (janpoo 12/08 15:54, 16:18:29 'B'): the setting is retired (always on where the car takes it, no saved
# value): its definition and off value row tests are gone with it, the condition lines with the condition; the reader and card
# tests read no value any more (the on path). KOVA kova_paramstree2_1208: 설정 은퇴 — 정의·끔 값 줄 시험 빠짐, 늘 켬 꼴.
from openpilot.kovapilot.vehicle.stock_lfa_green import apply_stock_lfa_green, stock_lfa_green_available
# KOVA kova_adrvonly2_1210 (proposed): the KOVA flags are in CarParams.kovaFlags
from openpilot.kovapilot.tests.kova_flags_compat_1210 import KOVA_OLD_CANFD_ANGLE_STEERING, kova_split

REPO = Path(__file__).parents[3]
ANGLE = int(HyundaiFlags.CANFD | HyundaiFlags.CANFD_CAMERA_SCC | KOVA_OLD_CANFD_ANGLE_STEERING | HyundaiFlags.EV)
GREEN = ALTERNATIVE_EXPERIENCE.STOCK_LFA_GREEN


def _cp(**kwargs):
  values = {"brand": "hyundai", "flags": ANGLE, "openpilotLongitudinalControl": False,
            "safetyConfigs": [{"safetyModel": "hyundaiCanfd", "safetyParam": 1}]}
  values.update(kwargs)
  return car.CarParams.new_message(**kova_split(values))


def test_condition_and_flag_on_angle_steering_only():
  for cp, expected in (
    (_cp(), True),
    (_cp(openpilotLongitudinalControl=True), True),
    (_cp(flags=ANGLE & ~int(KOVA_OLD_CANFD_ANGLE_STEERING)), False),
    (_cp(flags=ANGLE | int(HyundaiFlags.CANFD_LKA_STEER_MSG)), False),
    (_cp(flags=int(HyundaiFlags.CANFD)), False),
    (_cp(brand="toyota"), False),
    (_cp(dashcamOnly=True), False),
    (_cp(passive=True), False),
  ):
    assert stock_lfa_green_available(cp) == expected
    assert apply_stock_lfa_green(cp, True) == expected
    assert bool(cp.alternativeExperience & GREEN) == expected
    assert not apply_stock_lfa_green(cp, False)
    assert not cp.alternativeExperience & GREEN


def test_flag_leaves_other_flags():
  others = (ALTERNATIVE_EXPERIENCE.ALWAYS_ON_LATERAL | ALTERNATIVE_EXPERIENCE.STOCK_HDA_SYNC |
            ALTERNATIVE_EXPERIENCE.STOCK_HANDS_OFF_CLEAR | ALTERNATIVE_EXPERIENCE.STOCK_AUTO_CRUISE)
  cp = _cp(alternativeExperience=others)
  assert apply_stock_lfa_green(cp, True)
  assert cp.alternativeExperience == others | GREEN
  assert not apply_stock_lfa_green(cp, False)
  assert cp.alternativeExperience == others


def test_flag_bit_is_free_and_fits_int16():
  used = [v for k, v in vars(ALTERNATIVE_EXPERIENCE).items() if k.isupper() and k != "STOCK_LFA_GREEN"]
  assert GREEN == 256 and GREEN not in used and all(not (GREEN & v) for v in used)
  assert GREEN < 2 ** 15  # CarParams.alternativeExperience is Int16
  header = (REPO / "opendbc_repo/opendbc/safety/declarations.h")
  if header.exists():  # the submodule checkout (empty in some test copies)
    assert "#define ALT_EXP_STOCK_LFA_GREEN 256U" in header.read_text()


def test_read_setting():
  # kova_paramstree2_1208: no saved value is read - card turns it on at every start (the on path of a saved 1 before)
  card = (REPO / "openpilot/kovapilot/addon/card.py").read_text()
  assert "apply_stock_lfa_green(self.CP, True)" in card and "read_stock_lfa_green" not in card
  cp = _cp()
  assert apply_stock_lfa_green(cp, True) and cp.alternativeExperience & GREEN


def test_card_applies_it_once_per_session_next_start():
  card = (REPO / "openpilot/kovapilot/addon/card.py").read_text()
  hands_off = card.index("apply_stock_hands_off_clear(self.CP, read_stock_hands_off_clear(")
  green = card.index("apply_stock_lfa_green(self.CP, True)")  # kova_paramstree2_1208: no setting to read (always on)
  assert hands_off < green < card.index("apply_auto_blinker(self.CP")
  # kova_paramstree2_1208: no setting, so no session key of the gateway (apply_states.SESSION_KEYS) any more


def test_docs_have_the_setting():
  text = (REPO / "docs/kovapilot/KOVA_PARAMS.md").read_text(encoding="utf-8")
  assert "`steering.stock_lfa_green`" in text and "`stockLfaGreenCapable`" in text
