"""carrot's five Hyundai/Kia torque steering cars as kovapilot sees them (kova_carrotcarsimpl_1207, janpoo 2026-12-07 12:08 and
12:59): Azera 2023-24 (HYUNDAI_AZERA_7TH_GEN), Ioniq 5 N 2024 (HYUNDAI_IONIQ_5_N), Sonata 2024-25 (HYUNDAI_SONATA_2024), Kona
Hybrid 2024 (HYUNDAI_KONA_HEV_2ND_GEN), K5 Hybrid 2024 (KIA_K5_DL3_24_HEV).

kovapilot has no code for these cars: their CAN is handled in opendbc (CarParams), and the feature table
(setting_conditions.car_facts, facts) and the longitudinal switch follow that CarParams like on every other car. With the same
messages and switches each new car shows the features of an existing CAN-FD car with the same static flags (ICE or hybrid:
GENESIS_G80_2ND_GEN_FL, EV: HYUNDAI_IONIQ_5), and it is not dashcam. No drive of these cars has been seen: synthetic
fingerprints.
새 5종: kovapilot에는 이 차들 분기가 없고 CAN은 opendbc(CarParams)가 맡으며 기능 표·종방향 스위치는 다른 차처럼 그 CarParams를
따른다. 같은 메시지·스위치면 정적 flags가 같은 기존 CAN-FD 차와 같은 기능 표, 대시캠 아님. 주행 기록이 없어 지문은 합성.
"""
import copy
import itertools

from opendbc.car import gen_empty_fingerprint
from opendbc.car.hyundai.fingerprints import FW_VERSIONS
from opendbc.car.hyundai.hyundaicanfd import CanBus
from opendbc.car.hyundai.interface import CarInterface
from opendbc.car.hyundai.values import CAR, HyundaiFlags
from opendbc.car.structs import CarParams

from openpilot.kovapilot.config.setting_conditions import car_facts, facts
from openpilot.kovapilot.gateway.native_longitudinal import vehicle_capability, vehicle_dependency_conditions

NEW_CARS = ("HYUNDAI_AZERA_7TH_GEN", "HYUNDAI_IONIQ_5_N", "HYUNDAI_SONATA_2024", "HYUNDAI_KONA_HEV_2ND_GEN", "KIA_K5_DL3_24_HEV")
REFERENCE = {False: "GENESIS_G80_2ND_GEN_FL", True: "HYUNDAI_IONIQ_5"}


class FakeParams:
  def __init__(self, values):
    self.values = values

  def get(self, key):
    return self.values.get(key)

  def get_bool(self, key):
    return bool(self.values.get(key, False))


def fingerprints():
  """CAN-FD torque steering message sets: LFA (camera) or LKA (0x50 / 0x110), hybrid 0xFA, blind spot 0x1BA, buttons 0x1CF."""
  out = {}
  for lka, hybrid, bsm, buttons in itertools.product((None, 0x50, 0x110), (False, True), (False, True), (False, True)):
    fp = gen_empty_fingerprint()
    cam = CanBus(None, fp).CAM
    if lka is not None:
      fp[cam][lka] = 16 if lka == 0x50 else 32
    CAN = CanBus(None, fp, lka is not None)
    for addr, length in ((0x35, 32), (0xEA, 24), (0x175, 24), (0xA0, 24), (0x125, 16), (0x130, 16)):
      fp[CAN.ECAN][addr] = length
    fp[cam][0x1A0] = 32
    if hybrid:
      fp[CAN.ECAN][0xFA] = 32
    if bsm:
      fp[CAN.ECAN][0x1BA] = 24
    if buttons:
      fp[CAN.ECAN][0x1CF] = 8
    out[f"lka={lka} hybrid={hybrid} bsm={bsm} buttons={buttons}"] = fp
  return out


def car_fw(platform):
  return [CarParams.CarFw(ecu=ecu, address=address, subAddress=0, fwVersion=versions[0], brand="hyundai")
          for (ecu, address, _), versions in FW_VERSIONS[CAR[platform]].items()]


def car_params(platform, fingerprint, fw, alpha_long=False, is_release=False):
  return CarInterface.get_params(platform, copy.deepcopy(fingerprint), fw, alpha_long, is_release, False)


def kova_view(CP, alpha_long=False, release=False):
  params = FakeParams({"CarParams": CP.to_bytes(), "AlphaLongitudinalEnabled": alpha_long, "IsReleaseBranch": release})
  return car_facts(CP), facts(CP, params), vehicle_capability(params), vehicle_dependency_conditions(params)


def test_new_cars_are_seen_like_a_car_with_the_same_flags():
  checked = 0
  for name in NEW_CARS:
    ref = REFERENCE[bool(CAR[name].config.flags & HyundaiFlags.EV)]
    fw = car_fw(name)
    for case, fingerprint in fingerprints().items():
      for alpha_long in (False, True):
        for release in (False, True):
          CP = car_params(name, fingerprint, fw, alpha_long, release)
          other = car_params(ref, fingerprint, fw, alpha_long, release)
          key = (name, case, alpha_long, release)
          assert CP.carFingerprint == name, key
          assert not CP.dashcamOnly, key
          assert CP.steerControlType == CarParams.SteerControlType.torque, key
          assert int(CP.flags) == int(other.flags), key
          assert [(c.safetyModel, c.safetyParam) for c in CP.safetyConfigs] == \
                 [(c.safetyModel, c.safetyParam) for c in other.safetyConfigs], key
          assert kova_view(CP, alpha_long, release) == kova_view(other, alpha_long, release), key
          checked += 1
  assert checked == len(NEW_CARS) * 24 * 4


def test_new_cars_feature_values():
  # torque steering on the LFA camera path (camera SCC): always-on lateral supported, the blind-spot lane change only with
  # 0x1BA, stock cruise by default and the longitudinal switch offered but off until chosen; release builds: switch off
  for name in NEW_CARS:
    fp = fingerprints()["lka=None hybrid=False bsm=True buttons=True"]
    CP = car_params(name, fp, car_fw(name))
    _, conditions, capability, _ = kova_view(CP)
    assert conditions["independentLateralControl"] == "met", name
    assert conditions["blindSpotMonitor"] == "met", name
    assert conditions["stockCruiseSpeedOwner"] == "met", name
    assert capability == (True, False), name
    CP_release = car_params(name, fp, car_fw(name), is_release=True)
    assert kova_view(CP_release, release=True)[2] == (False, False), name
    CP_no_bsm = car_params(name, fingerprints()["lka=None hybrid=False bsm=False buttons=True"], car_fw(name))
    assert kova_view(CP_no_bsm)[1]["blindSpotMonitor"] == "unsupported", name
