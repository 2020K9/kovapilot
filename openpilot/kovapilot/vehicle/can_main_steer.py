"""KOVA kova_canmain_1209 (janpoo 12/09 20:20, 20:40 'can 은 main 을 켜는 것 자체가 조향', 21:01 '구현 진행하고 push해줘',
decisions 1 B and 2 A): on a Hyundai/Kia CAN car with stock longitudinal the cruise MAIN is the steering switch.

card sets ALTERNATIVE_EXPERIENCE.HYUNDAI_CAN_MAIN_STEER in CarParams.alternativeExperience on every supported car (always on, no
setting, once per vehicle session before pandad configures panda safety): the CAN cars of always-on lateral (hyundai,
hyundaiLegacy) whose cruise is the stock radar or camera SCC (opendbc car/hyundai/can_main_steer.py). panda then engages
always-on lateral when the MAIN turns on after a driver MAIN press or with the LFA button, and ends it when the MAIN turns off
(safety/modes/hyundai.h); selfdrived steers with it (bridges/always_lateral_runtime.py). With always-on steering or the automatic
cruise on, the car controller presses MAIN after ignition and in Park (and SET in Drive with the automatic cruise).
The LFA (LDW) button (BCM_PO_11 LDA_BTN, CarParams.flags HAS_LDA_BUTTON) turns the steering on and off like on CAN FD, except on
the cars in CAN_LFA_BUTTON_UNCONFIRMED until their signal is seen in a log.
KOVA: CAN 차(순정 종방향) MAIN = 조향 스위치 비트(지원 차면 늘 켬, 설정 없음, 시동마다 한 번). LFA(LDW) 버튼은 CAN FD 처럼 조향만 켜고 끔,
단 CAN_LFA_BUTTON_UNCONFIRMED 차는 기록으로 신호를 본 뒤.
KOVA kova_canmain2_1210 (janpoo 12/10 09:29 '자동크루즈나 항시조향에 따라, 종방향이랑은 상관 없잖아', 09:42 승인 ①A·②A):
the Hyundai/Kia CAN cars with openpilot longitudinal take the flag too (opendbc car/hyundai/can_oplong_main.py): the openpilot
MAIN starts with the settings only (always-on steering or the automatic cruise on) and is the steering switch the same way; the
CLU11 MAIN/SET copies and the LFA button stay with stock longitudinal (can_stock_main_steer_available).
KOVA kova_canmain2_1210: openpilot 종방향 CAN 차도 같은 비트(MAIN 시작 = 설정으로만, MAIN = 조향 스위치). CLU11 사본·LFA 버튼은 순정 종방향만.
"""
from opendbc.car.hyundai.can_main_steer import can_auto_main_enabled, can_auto_set_enabled, can_main_steer_supported
from opendbc.car.hyundai.can_oplong_main import can_oplong_main_supported  # KOVA kova_canmain2_1210
from opendbc.car.hyundai.values import HyundaiFlags
from opendbc.safety import ALTERNATIVE_EXPERIENCE
from openpilot.kovapilot.vehicle.always_lateral import always_on_lateral_supported

__all__ = ["CAN_LFA_BUTTON_UNCONFIRMED", "apply_can_main_steer", "can_auto_main_enabled", "can_auto_set_enabled",
           "can_lfa_button_engages", "can_main_steer_available", "can_main_steer_enabled",
           "can_oplong_main_enabled", "can_stock_main_steer_available"]  # KOVA kova_canmain2_1210

# KOVA kova_canmain_1209 (TASK 0.1 7): the LFA (LDW) button of these cars is not used until a log shows 0x391 and its bit 4
# changing with the press - remove the name then. KOVA kova_canmain_1209: 쏘렌토 LFA 버튼 = 신호 확인 뒤(확인되면 지울 줄).
CAN_LFA_BUTTON_UNCONFIRMED = ("KIA_SORENTO",)


def can_main_steer_available(CP) -> bool:
  # KOVA kova_canmain2_1210 (janpoo 12/10 09:29 '자동크루즈나 항시조향에 따라, 종방향이랑은 상관 없잖아', 09:42 승인 ①A·②A):
  # openpilot longitudinal CAN too (the MAIN is the steering switch whatever the longitudinal).
  # KOVA kova_canmain2_1210: openpilot 종방향 CAN 도.
  return always_on_lateral_supported(CP) and (can_main_steer_supported(CP) or can_oplong_main_supported(CP))


def can_stock_main_steer_available(CP) -> bool:
  """KOVA kova_canmain2_1210: the stock longitudinal CAN cars only (their CLU11 MAIN/SET copies, the stock automatic cruise and
  the LFA button). KOVA kova_canmain2_1210: 순정 종방향 CAN 만(CLU11 사본·순정 자동 크루즈·LFA 버튼)."""
  return always_on_lateral_supported(CP) and can_main_steer_supported(CP)


def can_oplong_main_enabled(CP) -> bool:
  """KOVA kova_canmain2_1210: openpilot longitudinal CAN with the flag: the openpilot MAIN of opendbc can_oplong_main.py.
  KOVA kova_canmain2_1210: openpilot 종방향 CAN(비트 32) — 콤마 MAIN 상태."""
  return can_main_steer_enabled(CP) and can_oplong_main_supported(CP)


def can_main_steer_enabled(CP) -> bool:
  return can_main_steer_available(CP) and bool(CP.alternativeExperience & ALTERNATIVE_EXPERIENCE.HYUNDAI_CAN_MAIN_STEER)


def can_lfa_button_engages(CP) -> bool:
  # KOVA kova_canmain2_1210: stock longitudinal only (panda reads 0x391 on that path). KOVA kova_canmain2_1210: 순정 종방향만.
  return (can_main_steer_enabled(CP) and bool(CP.flags & HyundaiFlags.HAS_LDA_BUTTON) and
          CP.carFingerprint not in CAN_LFA_BUTTON_UNCONFIRMED and can_main_steer_supported(CP))


def apply_can_main_steer(CP) -> bool:
  """Set or clear the flag on a CarParams builder (always on for the supported cars); returns whether it is set."""
  enabled = can_main_steer_available(CP)
  if enabled:
    CP.alternativeExperience |= ALTERNATIVE_EXPERIENCE.HYUNDAI_CAN_MAIN_STEER
  else:
    CP.alternativeExperience &= ~ALTERNATIVE_EXPERIENCE.HYUNDAI_CAN_MAIN_STEER
  return enabled
