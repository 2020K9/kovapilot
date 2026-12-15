"""Kia EV9 (KIA_EV9, the car carrot registers) as kovapilot sees it (kova_ev9impl_1205, janpoo 2026-12-05 09:29, decisions all A).

kovapilot has no EV9 code: the car's CAN is handled in opendbc (CarParams), and the feature table (setting_conditions.car_facts,
facts) and the longitudinal switch follow that CarParams like on every other car. With the same messages the EV9 gets the
IONIQ 9 CarParams decisions, so kovapilot shows it the same features; an EV9 that the angle steering profile does not take is
dashcam only and every feature reads 'this car does not support it'. No EV9 drive has been seen: synthetic fingerprints.
EV9: kovapilot에는 EV9 분기가 없고 CAN은 opendbc(CarParams)가 맡으며 기능 표·종방향 스위치는 다른 차처럼 그 CarParams를 따른다.
같은 메시지면 아이오닉 9와 같은 판단·같은 기능 표, 각도 프로필이 안 맞는 EV9는 대시캠이고 기능이 모두 '지원 안 함'.
"""
import copy

from opendbc.car import gen_empty_fingerprint
from opendbc.car.hyundai.fingerprints import FW_VERSIONS
from opendbc.car.hyundai.hyundaicanfd import CanBus
from opendbc.car.hyundai.interface import CarInterface
from opendbc.car.hyundai.radar_interface import GROUP3_MSG_COUNT, GROUP3_MSG_LEN, GROUP3_START_ADDR
from opendbc.car.hyundai.values import CANFD_ANGLE_LONGITUDINAL_PROFILE, CANFD_ANGLE_STEERING_PROFILE, CAR
from opendbc.car.structs import CarParams

from openpilot.kovapilot.config.setting_conditions import car_facts, facts
from openpilot.kovapilot.gateway.native_longitudinal import vehicle_capability, vehicle_dependency_conditions
# KOVA kova_adrvonly2_1210 (proposed): the KOVA flags are in CarParams.kovaFlags
from opendbc.car.hyundai.values import HyundaiKovaFlags

EV9 = "KIA_EV9"
IONIQ9 = "HYUNDAI_IONIQ_9"
DASHCAM_FACTS = {
  "openpilotLongitudinalApplied": "unsupported",
  "openpilotCruiseSpeedOwner": "unknown",
  # KOVA kova_teslanavlimitimpl_1211 (janpoo 10:35:47 '1. A'): + roadLimitSyncCapable (= openpilotCruiseSpeedOwner here). KOVA: 새 조건 칸
  "roadLimitSyncCapable": "unknown",
  "stockCruiseSpeedOwner": "unknown",
  "acceleratorDisengagementOff": "met",
  "independentLateralControl": "unsupported",
  "blindSpotMonitor": "unsupported",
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


class FakeParams:
  def __init__(self, values):
    self.values = values

  def get(self, key):
    return self.values.get(key)

  def get_bool(self, key):
    return bool(self.values.get(key, False))


def angle_fingerprint(bsm=False, side_cells=False, group3=False):
  """The IONIQ 9 camera-SCC angle steering messages (bus, address, length), with the optional frames kovapilot features read."""
  fingerprint = gen_empty_fingerprint()
  CAN = CanBus(None, fingerprint)
  for config in (CANFD_ANGLE_STEERING_PROFILE, CANFD_ANGLE_LONGITUDINAL_PROFILE):
    for requirement in config.required_messages:
      fingerprint[getattr(CAN, requirement.role.value)][requirement.address] = requirement.dlc
  if bsm:
    fingerprint[CAN.ECAN][0x1BA] = 24
  if side_cells:
    fingerprint[CAN.CAM][0x162] = 32
  if group3:
    for address in range(GROUP3_START_ADDR, GROUP3_START_ADDR + GROUP3_MSG_COUNT):
      fingerprint[CAN.ACAN][address] = GROUP3_MSG_LEN
  return fingerprint


def ev9_fw():
  return [CarParams.CarFw(ecu=ecu, address=address, subAddress=0, fwVersion=versions[0], brand="hyundai")
          for (ecu, address, _), versions in FW_VERSIONS[CAR.KIA_EV9].items()]


def car_params(platform, fingerprint, alpha_long=False, is_release=False):
  return CarInterface.get_params(platform, copy.deepcopy(fingerprint), ev9_fw(), alpha_long, is_release, False)


def kova_view(CP, alpha_long=False, release=False):
  params = FakeParams({"CarParams": CP.to_bytes(), "AlphaLongitudinalEnabled": alpha_long, "IsReleaseBranch": release})
  return car_facts(CP), facts(CP, params), vehicle_capability(params), vehicle_dependency_conditions(params)


def as_card_publishes(CP):
  """card.py (KOVA, CarParams setup): a dashcamOnly car runs passive, with the noOutput safety model."""
  passive = CP.copy()
  passive.passive = True
  config = CarParams.SafetyConfig()
  config.safetyModel = CarParams.SafetyModel.noOutput
  passive.safetyConfigs = [config]
  return passive


def test_ev9_with_the_ioniq9_messages_is_seen_like_the_ioniq9():
  checked = 0
  for extras in ({}, {"bsm": True}, {"bsm": True, "side_cells": True, "group3": True}):
    for alpha_long in (False, True):
      for release in (False, True):
        fingerprint = angle_fingerprint(**extras)
        ev9 = car_params(EV9, fingerprint, alpha_long, release)
        ioniq9 = car_params(IONIQ9, fingerprint, alpha_long, release)
        case = (extras, alpha_long, release)
        assert ev9.carFingerprint == EV9, case
        assert int(ev9.flags) == int(ioniq9.flags), case
        assert [(c.safetyModel, c.safetyParam) for c in ev9.safetyConfigs] == \
               [(c.safetyModel, c.safetyParam) for c in ioniq9.safetyConfigs], case
        for field in ("steerControlType", "dashcamOnly", "alphaLongitudinalAvailable", "openpilotLongitudinalControl",
                      "pcmCruise", "radarUnavailable", "kovaFlags"):
          assert getattr(ev9, field) == getattr(ioniq9, field), (field, case)
        assert kova_view(ev9, alpha_long, release) == kova_view(ioniq9, alpha_long, release), case
        checked += 1
  assert checked == 12
  # the IONIQ 9 values it follows: angle steering, panda 1033 (1037 with openpilot longitudinal), always-on lateral and the
  # blind-spot lane change supported, the longitudinal switch offered but off until chosen (stock cruise by default)
  ev9 = car_params(EV9, angle_fingerprint(bsm=True))
  assert ev9.kovaFlags & HyundaiKovaFlags.CANFD_ANGLE_STEERING and ev9.steerControlType == CarParams.SteerControlType.angle
  assert [(c.safetyModel, c.safetyParam) for c in ev9.safetyConfigs] == [(CarParams.SafetyModel.hyundaiCanfd, 1033)]
  _, conditions, capability, _ = kova_view(ev9)
  assert conditions["independentLateralControl"] == "met" and conditions["blindSpotMonitor"] == "met"
  assert conditions["stockCruiseSpeedOwner"] == "met"
  assert capability == (True, False)


def test_ev9_the_angle_profile_does_not_take_is_dashcam_with_no_feature():
  base = angle_fingerprint(bsm=True)
  CAN = CanBus(None, base)
  variants = {}
  for name, address, length in (("lka", 0x50, 16), ("hda2_lkas_alt", 0x110, 32)):
    variants[name] = copy.deepcopy(base)
    variants[name][CAN.CAM][address] = length
  variants["no_0xcb"] = copy.deepcopy(base)
  variants["no_0xcb"][CAN.CAM].pop(0xCB)
  variants["accelerator_length"] = copy.deepcopy(base)
  variants["accelerator_length"][CAN.ECAN][0x35] = 24
  for name, fingerprint in variants.items():
    for alpha_long in (False, True):
      CP = car_params(EV9, fingerprint, alpha_long)
      assert CP.dashcamOnly, name
      assert not CP.kovaFlags & HyundaiKovaFlags.CANFD_ANGLE_STEERING, name
      # as opendbc gives it and as card publishes it (passive, noOutput): no feature on this car
      for seen in (CP, as_card_publishes(CP)):
        params = FakeParams({"CarParams": seen.to_bytes(), "AlphaLongitudinalEnabled": alpha_long})
        assert facts(seen, params) == DASHCAM_FACTS, (name, alpha_long, seen.passive)
        assert vehicle_capability(params) == (False, False), (name, alpha_long)
        assert vehicle_dependency_conditions(params)["openpilotLongitudinalApplied"] == "unsupported"
