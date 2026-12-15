"""KOVA kova_adrvonly2_1210 (janpoo 12/10 10:17 '가'·11:08 '추가 칸'·11:20 '그렇게 해줘'): kovapilot reads the KOVA car flags in
CarParams.kovaFlags (opendbc car/kova_flags.py): the Hyundai ones (angle steering, SPAS turn signal, ...) with the brand, the
brand-independent always-on lateral LFA-only mark from the highest bit, set by card per session on every car. The panda safety
param and alternative experience card sets are as before.
KOVA kova_adrvonly2_1210: kovapilot 은 우리 차 표시를 kovaFlags 칸에서 읽는다(현대 표시는 브랜드와 같이, LFA 로만 항시 조향은 공통 맨 위
비트를 card 가 모든 차에 씀). card 가 세우는 판다 값·대체 경험 비트는 전과 같다."""
import os
import re
from types import SimpleNamespace

from opendbc.car import gen_empty_fingerprint, structs
from opendbc.car.fingerprints import FW_VERSIONS
from opendbc.car.hyundai.hyundaicanfd import CanBus
from opendbc.car.hyundai.interface import CarInterface
from opendbc.car.hyundai.radar_interface import GROUP3_MSG_COUNT, GROUP3_MSG_LEN, GROUP3_START_ADDR
from opendbc.car.hyundai.values import CANFD_ANGLE_LONGITUDINAL_PROFILE, CANFD_ANGLE_STEERING_PROFILE, CAR, HyundaiKovaFlags, HyundaiSafetyFlags
from opendbc.car.kova_flags import KovaFlags
from opendbc.safety import ALTERNATIVE_EXPERIENCE as AE

from openpilot.kovapilot.gateway.apply_states import ALWAYS_ON_KEY, _session_flags
from openpilot.kovapilot.longitudinal.standstill_hold import hold_available
from openpilot.kovapilot.navigation.nav_blinker import nav_blinker_output_supported
from openpilot.kovapilot.vehicle.always_lateral import always_on_lateral_lfa_only, apply_always_on_lateral
from openpilot.kovapilot.vehicle.auto_blinker import adrv_blinker_hold_supported, apply_adrv_blinker_hold, apply_auto_blinker

LFA_ONLY = int(KovaFlags.ALWAYS_ON_LATERAL_LFA_ONLY)
KP = os.path.normpath(os.path.join(os.path.dirname(__file__), "..", ".."))
MOVED = ("CANFD_ANGLE_STEERING", "CANFD_LONGITUDINAL_CANDIDATE", "CANFD_RADAR_GROUP3", "CANFD_SIDE_CELLS")


def ioniq9(alpha_long=False, angle=True, spas=True):
  fingerprint = gen_empty_fingerprint()
  CAN = CanBus(None, fingerprint)
  for config in ((CANFD_ANGLE_STEERING_PROFILE, CANFD_ANGLE_LONGITUDINAL_PROFILE) if angle else ()):
    for requirement in config.required_messages:
      fingerprint[getattr(CAN, requirement.role.value)][requirement.address] = requirement.dlc
  for addr in range(GROUP3_START_ADDR, GROUP3_START_ADDR + GROUP3_MSG_COUNT):
    fingerprint[CAN.ACAN][addr] = GROUP3_MSG_LEN
  fingerprint[CAN.CAM][0x162] = 32
  fingerprint[CAN.CAM][0x1EA] = 32  # the camera ADRV_0x1ea of the start fingerprint (the car of kova_adrvonly2_1210 3단계 "가")
  if spas:
    fingerprint[CAN.ECAN].update({0x165: 24, 0x16A: 32, 0x3C1: 8})
  fw = [structs.CarParams.CarFw(ecu=ecu, address=address, subAddress=0, fwVersion=versions[0])
        for (ecu, address, _), versions in FW_VERSIONS[CAR.HYUNDAI_IONIQ_9].items()]
  CP = CarInterface.get_params(CAR.HYUNDAI_IONIQ_9, fingerprint, fw, alpha_long, False, False)
  CP.alternativeExperience = 0
  return CP


def other_brand():
  CP = structs.CarParams.new_message()
  CP.brand = "toyota"
  CP.safetyConfigs = [structs.CarParams.SafetyConfig(safetyModel=structs.CarParams.SafetyModel.toyota)]
  return CP


def test_lfa_only_is_the_brand_independent_bit():
  CP = ioniq9()
  assert CP.kovaFlags & HyundaiKovaFlags.CANFD_ANGLE_STEERING
  before = int(CP.kovaFlags)
  assert apply_always_on_lateral(CP, False)  # setting off: the LFA button car keeps the panda flag
  assert CP.alternativeExperience & AE.ALWAYS_ON_LATERAL
  assert CP.kovaFlags == before | LFA_ONLY and always_on_lateral_lfa_only(CP)
  assert not CP.kovaAlwaysOnLateralLfaOnlyDEPRECATED
  assert apply_always_on_lateral(CP, True)  # setting on: the bit is cleared again, the Hyundai bits stay
  assert CP.kovaFlags == before and not always_on_lateral_lfa_only(CP)
  toyota = other_brand()
  apply_always_on_lateral(toyota, False)
  assert toyota.kovaFlags == 0 and not always_on_lateral_lfa_only(toyota)
  # the old field alone does not count any more
  old = ioniq9()
  old.kovaAlwaysOnLateralLfaOnlyDEPRECATED = True
  assert not always_on_lateral_lfa_only(old)


def test_applied_always_on_reads_the_bit():
  CP = ioniq9()
  apply_always_on_lateral(CP, False)
  assert not _session_flags(CP.as_reader()).flag[ALWAYS_ON_KEY]
  apply_always_on_lateral(CP, True)
  assert _session_flags(CP.as_reader()).flag[ALWAYS_ON_KEY]


def test_turn_signal_car_reads_the_hyundai_bit_with_the_brand():
  CP = ioniq9()
  assert CP.kovaFlags & HyundaiKovaFlags.SPAS_BLINKER and nav_blinker_output_supported(CP)
  assert not nav_blinker_output_supported(ioniq9(spas=False))
  stand_in = SimpleNamespace(brand="tesla", kovaFlags=int(HyundaiKovaFlags.SPAS_BLINKER))
  assert not nav_blinker_output_supported(stand_in)  # the same bit means something else on another brand
  old = ioniq9(spas=False)
  old.kovaSpasBlinkerDEPRECATED = True
  assert not nav_blinker_output_supported(old)


def test_angle_steering_readers():
  long_car = ioniq9(alpha_long=True)
  assert long_car.openpilotLongitudinalControl and hold_available(long_car)
  old = long_car.as_reader().as_builder()
  old.kovaFlags = 0
  old.flags = int(old.flags) | 2 ** 28  # the old place of CANFD_ANGLE_STEERING
  assert not hold_available(old)
  CP = ioniq9()
  apply_auto_blinker(CP, 2)
  assert CP.safetyConfigs[-1].safetyParam & HyundaiSafetyFlags.CANFD_SPAS_BLINKER
  assert adrv_blinker_hold_supported(CP)
  old = CP.as_reader().as_builder()
  old.kovaFlags = int(HyundaiKovaFlags.SPAS_BLINKER)
  old.flags = int(old.flags) | 2 ** 28
  assert not adrv_blinker_hold_supported(old)


def test_card_panda_values():
  # the safety param bits card sets per session, from the new field (as before from CarParams.flags and the Bool fields)
  for blinker, adrv, expect in ((0, False, 0), (1, False, 2048), (2, False, 2048), (2, True, 2048 | 4096), (0, True, 0)):
    CP = ioniq9()
    base = int(CP.safetyConfigs[-1].safetyParam)
    assert base & HyundaiSafetyFlags.CANFD_ANGLE_STEERING
    apply_auto_blinker(CP, blinker)
    apply_adrv_blinker_hold(CP, adrv)
    assert CP.safetyConfigs[-1].safetyParam == base | expect, (blinker, adrv)
  plain = ioniq9(angle=False)
  apply_auto_blinker(plain, 2)
  apply_adrv_blinker_hold(plain, True)
  assert not plain.safetyConfigs[-1].safetyParam & HyundaiSafetyFlags.CANFD_ADRV_BLINK_HOLD


def test_kovapilot_code_reads_the_new_field():
  pattern = re.compile(r"HyundaiFlags\.(" + "|".join(MOVED) + r")\b|TeslaFlags\.(PASSIVE_ONLY|GEN2_LAYOUT|GEN2_VEHICLE_BUS)\b|" +
                       r"\bkovaSpasBlinker\b(?!DEPRECATED)|\bkovaAlwaysOnLateralLfaOnly\b(?!DEPRECATED)")
  found = []
  for top in ("kovapilot", "selfdrive", "system"):
    for root, _, names in os.walk(os.path.join(KP, top)):
      if os.sep + "tests" in root or os.sep + "test" + os.sep in root + os.sep:
        continue
      for name in names:
        if not name.endswith(".py") or name.startswith("test_"):
          continue
        path = os.path.join(root, name)
        for no, line in enumerate(open(path, encoding="utf-8"), 1):
          code = line.split("#", 1)[0]
          if pattern.search(code) and "was CarParams." not in line:
            found.append(f"{os.path.relpath(path, KP)}:{no}")
  assert found == []
