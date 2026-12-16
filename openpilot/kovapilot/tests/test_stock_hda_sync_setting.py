"""Stock MAIN/LFA sync setting (steering.stock_hda_sync, janpoo 11/29 01:39 and 01:45): default on, the panda flag
only on Hyundai CAN FD angle steering with camera SCC and openpilot longitudinal; off keeps the old behavior."""
from pathlib import Path

from opendbc.car.hyundai.values import HyundaiFlags
from opendbc.car.structs import car
from opendbc.safety import ALTERNATIVE_EXPERIENCE

# kova_paramstree2_1208 (janpoo 12/08 13:33:17): the setting is retired (always on, no saved value): its definition test is gone,
# the reader test reads no value any more (the on path). KOVA kova_paramstree2_1208: 설정 은퇴 — 정의 시험 빠짐, 읽기 시험은 늘 켬 꼴.
from openpilot.kovapilot.vehicle.stock_hda_sync import apply_stock_hda_sync
# KOVA kova_adrvonly2_1210 (proposed): the KOVA flags are in CarParams.kovaFlags
from openpilot.kovapilot.tests.kova_flags_compat_1210 import KOVA_OLD_CANFD_ANGLE_STEERING, KOVA_OLD_CANFD_LONGITUDINAL_CANDIDATE, kova_split

ANGLE_LONG = int(HyundaiFlags.CANFD | HyundaiFlags.CANFD_CAMERA_SCC | KOVA_OLD_CANFD_ANGLE_STEERING |
                 KOVA_OLD_CANFD_LONGITUDINAL_CANDIDATE | HyundaiFlags.EV)


def _cp(**kwargs):
  values = {"brand": "hyundai", "flags": ANGLE_LONG, "openpilotLongitudinalControl": True,
            "safetyConfigs": [{"safetyModel": "hyundaiCanfd", "safetyParam": 1}]}
  values.update(kwargs)
  return car.CarParams.new_message(**kova_split(values))


def _set(cp):
  return bool(cp.alternativeExperience & ALTERNATIVE_EXPERIENCE.STOCK_HDA_SYNC)


def test_flag_only_on_angle_steering_camera_scc_openpilot_longitudinal():
  for cp, expected in (
    (_cp(), True),
    (_cp(openpilotLongitudinalControl=False), False),
    (_cp(flags=ANGLE_LONG & ~int(KOVA_OLD_CANFD_ANGLE_STEERING)), False),
    (_cp(flags=ANGLE_LONG & ~int(HyundaiFlags.CANFD_CAMERA_SCC)), False),
    (_cp(flags=ANGLE_LONG & ~int(KOVA_OLD_CANFD_LONGITUDINAL_CANDIDATE)), False),
    (_cp(flags=ANGLE_LONG | int(HyundaiFlags.CANFD_LKA_STEER_MSG)), False),
    (_cp(flags=ANGLE_LONG | int(HyundaiFlags.CANFD_ALT_BUTTONS)), False),
    (_cp(flags=int(HyundaiFlags.CANFD)), False),
    (_cp(brand="toyota"), False),
    (_cp(passive=True), False),
    (_cp(safetyConfigs=[{"safetyModel": "noOutput"}]), False),
  ):
    assert apply_stock_hda_sync(cp, True) == expected
    assert _set(cp) == expected
    assert not apply_stock_hda_sync(cp, False)
    assert not _set(cp)


def test_setting_off_leaves_other_flags():
  cp = _cp(alternativeExperience=ALTERNATIVE_EXPERIENCE.ALWAYS_ON_LATERAL | ALTERNATIVE_EXPERIENCE.PEDAL_RESUME)
  assert apply_stock_hda_sync(cp, True)
  assert not apply_stock_hda_sync(cp, False)
  assert cp.alternativeExperience == ALTERNATIVE_EXPERIENCE.ALWAYS_ON_LATERAL | ALTERNATIVE_EXPERIENCE.PEDAL_RESUME


def test_read_setting():
  # kova_paramstree2_1208: no saved value is read - card turns it on at every start (the on path of a saved 1 before)
  card = (Path(__file__).parents[2] / "kovapilot" / "addon" / "card.py").read_text()
  assert "apply_stock_hda_sync(self.CP, True)" in card and "read_stock_hda_sync" not in card
  cp = _cp()
  assert apply_stock_hda_sync(cp, True) and _set(cp)
