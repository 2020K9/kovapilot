"""KOVA kova_stockinfo_1209 (janpoo 12/09 09:17:23 '콤마가 조향중일때는 항상 많은 정보를 최대한 받을 수 있어야해', 12:18:48 'A 로 하자',
13:29:27 'master-jh에 작업해주고 … 실험실로 안 만들고 바로 적용하자'): keep the stock camera info while openpilot steers, always on for
the supported cars (no setting, no switch): the car decision (the janpoo car IONIQ 9 with openpilot longitudinal yes, stock
longitudinal and the Sorento no), the panda flag from the next start (other flags untouched), card sets it once per start without
reading any setting, and no KovaParams setting or condition was added for it. New tests only.
KOVA kova_stockinfo_1209: 조향 중 순정 정보 새 시험(지원 차면 늘 켬·설정 없음·지원 차 판단·다음 시동 비트·다른 비트 손 0). 옛 시험 손 0."""
from pathlib import Path

from opendbc.car import gen_empty_fingerprint
from opendbc.car.hyundai.interface import CarInterface
from opendbc.car.hyundai.tests import test_hyundai  # the module, not its classes (pytest would collect them here)
from opendbc.car.hyundai.values import CAR, HyundaiFlags
from opendbc.car.structs import car
from opendbc.safety import ALTERNATIVE_EXPERIENCE
from openpilot.kovapilot.config.kova_params import load_bundled_catalog
from openpilot.kovapilot.vehicle.stock_hda_road import stock_hda_road_available
from openpilot.kovapilot.vehicle.steer_stock_info import apply_steer_stock_info, steer_stock_info_available, steer_stock_info_enabled
# KOVA kova_adrvonly2_1210 (proposed): the KOVA flags are in CarParams.kovaFlags
from openpilot.kovapilot.tests.kova_flags_compat_1210 import KOVA_OLD_CANFD_ANGLE_STEERING, KOVA_OLD_CANFD_LONGITUDINAL_CANDIDATE, kova_split

REPO = Path(__file__).parents[3]
FLAG = ALTERNATIVE_EXPERIENCE.STEER_STOCK_INFO
LONG = int(HyundaiFlags.CANFD | HyundaiFlags.CANFD_CAMERA_SCC | KOVA_OLD_CANFD_ANGLE_STEERING | HyundaiFlags.EV |
           KOVA_OLD_CANFD_LONGITUDINAL_CANDIDATE)


def _cp(**kwargs):
  values = {"brand": "hyundai", "flags": LONG, "openpilotLongitudinalControl": True,
            "safetyConfigs": [{"safetyModel": "hyundaiCanfd", "safetyParam": 1}]}
  values.update(kwargs)
  return car.CarParams.new_message(**kova_split(values))


def _ioniq9_cp(long=True):
  fingerprint = test_hyundai.TestHyundaiFingerprint._ioniq9_fingerprint()
  return CarInterface.get_params(CAR.HYUNDAI_IONIQ_9, fingerprint, test_hyundai.TestHyundaiFingerprint._ioniq9_fw(), long, False, False)


def _sorento_cp():
  return CarInterface.get_params(CAR.KIA_SORENTO, gen_empty_fingerprint(), [], True, False, False)


def test_supported_cars_janpoo_ioniq9_yes_sorento_no():
  assert steer_stock_info_available(_ioniq9_cp())
  for cp in (_sorento_cp(), _ioniq9_cp(long=False)):
    assert not steer_stock_info_available(cp)


def test_supported_cars_are_the_wake_up_and_0x4a3_copy_cars():
  for cp in (_cp(), _cp(openpilotLongitudinalControl=False), _cp(flags=LONG | int(HyundaiFlags.CANFD_LKA_STEER_MSG)),
             _cp(flags=LONG & ~int(KOVA_OLD_CANFD_ANGLE_STEERING)), _cp(brand="toyota"), _cp(passive=True),
             _ioniq9_cp(), _ioniq9_cp(long=False), _sorento_cp()):
    assert steer_stock_info_available(cp) == stock_hda_road_available(cp)


def test_flag_next_start_on_supported_cars_only():
  for cp, expected in ((_cp(), True), (_cp(openpilotLongitudinalControl=False), False),
                       (_cp(flags=LONG & ~int(KOVA_OLD_CANFD_ANGLE_STEERING)), False), (_cp(brand="toyota"), False),
                       (_cp(passive=True), False), (_ioniq9_cp(), True), (_ioniq9_cp(long=False), False), (_sorento_cp(), False)):
    assert apply_steer_stock_info(cp) == expected  # card: always requested, the car decides
    assert bool(cp.alternativeExperience & FLAG) == expected and steer_stock_info_enabled(cp) == expected
    assert not apply_steer_stock_info(cp, False)
    assert not cp.alternativeExperience & FLAG and not steer_stock_info_enabled(cp)
  others = (ALTERNATIVE_EXPERIENCE.ALWAYS_ON_LATERAL | ALTERNATIVE_EXPERIENCE.STOCK_HDA_SYNC | ALTERNATIVE_EXPERIENCE.STOCK_HDA_ROAD |
            ALTERNATIVE_EXPERIENCE.STOCK_LFA_GREEN | ALTERNATIVE_EXPERIENCE.STOCK_HANDS_OFF_CLEAR |
            ALTERNATIVE_EXPERIENCE.STOCK_AUTO_CRUISE | ALTERNATIVE_EXPERIENCE.LANE_DEPARTURE_HAPTIC | ALTERNATIVE_EXPERIENCE.PEDAL_RESUME)
  cp = _cp(alternativeExperience=others)
  assert apply_steer_stock_info(cp) and cp.alternativeExperience == others | FLAG
  assert not apply_steer_stock_info(cp, False) and cp.alternativeExperience == others
  cp = _sorento_cp()
  cp.alternativeExperience = others
  assert not apply_steer_stock_info(cp) and cp.alternativeExperience == others  # a car without it: the same flags as before


def test_flag_bit_is_free_and_fits_int16():
  used = [v for k, v in vars(ALTERNATIVE_EXPERIENCE).items() if k.isupper() and k not in ("STEER_STOCK_INFO", "DEFAULT")]
  assert FLAG == 64 and all(not (FLAG & v) for v in used)
  assert sum(used) + FLAG < 2 ** 15  # CarParams.alternativeExperience is Int16
  header = REPO / "opendbc_repo/opendbc/safety/declarations.h"
  if header.exists() and "ALT_EXP" in header.read_text():  # the submodule checkout (empty in some test copies)
    assert "#define ALT_EXP_STEER_STOCK_INFO 64U" in header.read_text()


def test_card_sets_it_once_per_start_without_a_setting():
  card = (REPO / "openpilot/kovapilot/addon/card.py").read_text()
  ldw = card.index("apply_lane_departure_haptic(self.CP, read_lane_departure_haptic(")
  info = card.index("apply_steer_stock_info(self.CP, True)")
  assert ldw < info < card.index("apply_auto_blinker(self.CP")
  assert card.count("apply_steer_stock_info(") == 1
  assert "read_steer_stock_info" not in card


def test_no_setting_and_no_condition():
  catalog = load_bundled_catalog()
  keys = [s["key"] for s in catalog["settings"]]
  assert "labs.steer_stock_info" not in keys and not any("steer_stock_info" in k for k in keys)
  assert "steerStockInfo" not in (REPO / "openpilot/kovapilot/config/kova_params.json").read_text()
  assert "steerStockInfo" not in (REPO / "openpilot/kovapilot/config/setting_conditions.py").read_text()
