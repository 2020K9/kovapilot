"""K8 hybrid (KIA_K8_HEV_1ST_GEN, the car carrot registers) as kovapilot sees it (kova_k8prep_1204, janpoo 2026-12-04 19:54/19:57).

kovapilot has no K8 code: the car's CAN is handled in opendbc (CarParams), and the feature table (setting_conditions.facts)
and the longitudinal switch follow that CarParams like on every other car. These tests pin what the K8 CarParams gives:
torque steering (LKA), hybrid gas pedal (0xFA or 0x105), stock cruise only, dashcam when the camera sends LFA_ALT (0xCB)
without the angle steering profile.
K8 하이브리드: kovapilot에는 K8 분기가 없고, CAN은 opendbc(CarParams)가 맡으며 기능 표·종방향 스위치는 다른 차처럼 그 CarParams를
따른다. 여기서는 K8 CarParams가 주는 것(토크 조향·하이브리드 가속 페달·순정 크루즈만·0xCB면 대시캠)을 고정한다.
"""
import copy

from opendbc.car import gen_empty_fingerprint
from opendbc.car.hyundai.fingerprints import FW_VERSIONS
from opendbc.car.hyundai.interface import CarInterface
from opendbc.car.hyundai.values import CAR, HyundaiFlags
from opendbc.car.structs import CarParams

from openpilot.kovapilot.config.setting_conditions import facts
from openpilot.kovapilot.gateway.native_longitudinal import vehicle_capability, vehicle_dependency_conditions
# KOVA kova_adrvonly2_1210 (proposed): the KOVA flags are in CarParams.kovaFlags
from opendbc.car.hyundai.values import HyundaiKovaFlags

K8 = CAR.KIA_K8_HEV_1ST_GEN
# from the public CI route 78ad5150de133637/2023-09-13--16-15-57 (opendbc routes.py), LKA steering harness: E-CAN = bus 1
CAMERA_SIDE = {0x50: 16, 0x51: 32, 0x160: 16, 0x210: 32, 0x2A4: 24}  # bus 0 and 2
ECAN = {0xA0: 24, 0xEA: 24, 0xFA: 32, 0x105: 32, 0x125: 16, 0x12A: 16, 0x130: 16, 0x160: 16, 0x165: 24, 0x16A: 32, 0x175: 24,
        0x1A0: 32, 0x1AA: 16, 0x1BA: 24, 0x1CF: 8, 0x1E0: 16, 0x1E5: 16, 0x1EA: 32, 0x4A3: 8}
LKA, HYBRID_GAS, LONG = 16, 2, 4  # HyundaiSafetyFlags

STOCK_CRUISE_FACTS = {
  "openpilotLongitudinalApplied": "unsupported",
  "openpilotCruiseSpeedOwner": "unsupported",
  # KOVA kova_teslanavlimitimpl_1211 (janpoo 10:35:47 '1. A'): + roadLimitSyncCapable (= openpilotCruiseSpeedOwner here). KOVA: 새 조건 칸
  "roadLimitSyncCapable": "unsupported",
  "stockCruiseSpeedOwner": "met",
  "acceleratorDisengagementOff": "met",
  "independentLateralControl": "met",
  "blindSpotMonitor": "met",
  "blinkerOutput": "unsupported",
  "radarTracks": "unsupported",
  "handsOffClearCapable": "unsupported",
  "autoCruiseCapable": "unsupported",
  # kova_paramstree2_1208: stockHdaSyncCapable and stockLfaGreenCapable (kova_lfagreen3_1208) retired
  # kova_ldwvib_1209: + the condition laneDepartureHaptic (lane departure vibration, Hyundai/Kia CAN FD angle steering + CCNC_0x162)
  "laneDepartureHaptic": "unsupported",
  # kova_adrvhold2_1209: + the condition adrvBlinkerHold (the driver's turn signal hold by 0x1EA, Hyundai/Kia CAN FD angle steering)
  "adrvBlinkerHold": "unsupported",
}
# KOVA kova_teslanavlimitimpl_1211 (janpoo 10:35:47 '1. A'): + roadLimitSyncCapable = openpilotCruiseSpeedOwner (unknown). KOVA: 새 조건 칸
DASHCAM_FACTS = {**STOCK_CRUISE_FACTS, "openpilotCruiseSpeedOwner": "unknown", "roadLimitSyncCapable": "unknown", "stockCruiseSpeedOwner": "unknown",
                 "independentLateralControl": "unsupported", "blindSpotMonitor": "unsupported"}


class FakeParams:
  def __init__(self, values):
    self.values = values

  def get(self, key):
    return self.values.get(key)

  def get_bool(self, key):
    return bool(self.values.get(key, False))


def k8_fingerprint(drop=(), camera_cb=False):
  fingerprint = gen_empty_fingerprint()
  for bus in (0, 2):
    fingerprint[bus].update(CAMERA_SIDE)
  fingerprint[1].update({addr: length for addr, length in ECAN.items() if addr not in drop})
  if camera_cb:
    fingerprint[2][0xCB] = 24
  return fingerprint


def k8_fw():
  car_fw = [CarParams.CarFw(ecu=ecu, address=address, subAddress=0, fwVersion=versions[0], brand="hyundai")
            for (ecu, address, _), versions in FW_VERSIONS[K8].items()]
  # the ADAS ECU answers on this car (CI route carFw): openpilot longitudinal would have to disable it
  car_fw.append(CarParams.CarFw(ecu=CarParams.Ecu.adas, address=0x730, subAddress=0, fwVersion=b"\xf1\x00GL3HADRV 1.00 1.03 210618",
                                brand="hyundai"))
  return car_fw


def k8_car_params(fingerprint, alpha_long=False):
  return CarInterface.get_params(str(K8), copy.deepcopy(fingerprint), k8_fw(), alpha_long, False, False)


def test_k8_is_lka_torque_hybrid_on_stock_cruise_only():
  for alpha_long in (False, True):
    CP = k8_car_params(k8_fingerprint(), alpha_long)
    assert CP.carFingerprint == K8
    assert CP.flags & HyundaiFlags.CANFD_LKA_STEER_MSG and CP.flags & HyundaiFlags.HYBRID and CP.flags & HyundaiFlags.HAS_BSM
    assert not CP.kovaFlags & HyundaiKovaFlags.CANFD_ANGLE_STEERING
    assert CP.steerControlType == CarParams.SteerControlType.torque
    assert not CP.dashcamOnly
    assert [(c.safetyModel, c.safetyParam) for c in CP.safetyConfigs] == [(CarParams.SafetyModel.hyundaiCanfd, LKA | HYBRID_GAS)]
    assert not CP.alphaLongitudinalAvailable and not CP.openpilotLongitudinalControl and CP.pcmCruise

    params = FakeParams({"CarParams": CP.to_bytes(), "AlphaLongitudinalEnabled": alpha_long})
    assert facts(CP, params) == STOCK_CRUISE_FACTS
    # the longitudinal switch says 'this car does not support it', saved or not
    assert vehicle_capability(params) == (False, False)
    assert vehicle_dependency_conditions(params)["openpilotLongitudinalApplied"] == "unsupported"


def test_k8_hybrid_gas_pedal_from_0xfa_or_0x105():
  for drop, safety_param in (((), LKA | HYBRID_GAS), ((0x105,), LKA | HYBRID_GAS), ((0xFA,), LKA | HYBRID_GAS),
                             ((0xFA, 0x105), LKA)):
    CP = k8_car_params(k8_fingerprint(drop=drop))
    assert bool(CP.flags & HyundaiFlags.HYBRID) == bool(safety_param & HYBRID_GAS), drop
    assert CP.safetyConfigs[-1].safetyParam == safety_param, drop
    assert not CP.safetyConfigs[-1].safetyParam & LONG
    assert facts(CP, FakeParams({})) == STOCK_CRUISE_FACTS, drop


def test_k8_angle_frame_without_the_angle_profile_is_dashcam():
  for alpha_long in (False, True):
    CP = k8_car_params(k8_fingerprint(camera_cb=True), alpha_long)
    assert CP.dashcamOnly
    assert [(c.safetyModel, c.safetyParam) for c in CP.safetyConfigs] == [(CarParams.SafetyModel.noOutput, 0)]
    params = FakeParams({"CarParams": CP.to_bytes(), "AlphaLongitudinalEnabled": alpha_long})
    assert facts(CP, params) == DASHCAM_FACTS
    assert vehicle_capability(params) == (False, False)
