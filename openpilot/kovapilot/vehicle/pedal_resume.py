"""Pedal resume panda flag (ALT_EXP_PEDAL_RESUME), chosen once per vehicle session.

card sets the flag in CarParams.alternativeExperience before pandad configures panda safety when
engagement.auto_cruise (automatic cruise) is on, so a changed setting reaches panda from the next start. With the flag,
panda allows controls when the driver releases the brake or presses the accelerator while cruise is available.
"""
from opendbc.car.hyundai.can_oplong_main import can_oplong_main_enabled  # KOVA kova_canmain2_1210
from opendbc.car.hyundai.values import HyundaiFlags
from opendbc.safety import ALTERNATIVE_EXPERIENCE

IGNORED_SAFETY_MODELS = ("noOutput", "silent")


def pedal_resume_supported(CP) -> bool:
  # KOVA kova_canmain2_1210 (janpoo 12/10 09:29 '자동크루즈나 항시조향에 따라, 종방향이랑은 상관 없잖아', 09:42 승인 ①A·②A):
  # Hyundai/Kia CAN with openpilot longitudinal and HYUNDAI_CAN_MAIN_STEER too (decision 2 A): its panda mode (hyundai.h) takes
  # the flag with the openpilot MAIN. card sets HYUNDAI_CAN_MAIN_STEER before this flag (selfdrive/car/card.py).
  # KOVA kova_canmain2_1210: CAN openpilot 종방향(비트 32)도 판다가 페달 허락(②A). card 가 비트 32 를 먼저 세움.
  if can_oplong_main_enabled(CP) and not (CP.passive or CP.dashcamOnly or CP.notCar):
    models = [config.safetyModel for config in CP.safetyConfigs]
    return all(model in IGNORED_SAFETY_MODELS for model in models[:-1])
  if (CP.brand != "hyundai" or not CP.flags & HyundaiFlags.CANFD or not CP.openpilotLongitudinalControl or CP.pcmCruise or
      CP.passive or CP.dashcamOnly or CP.notCar or len(CP.safetyConfigs) == 0):
    return False
  models = [config.safetyModel for config in CP.safetyConfigs]
  return models[-1] == "hyundaiCanfd" and all(model in IGNORED_SAFETY_MODELS for model in models[:-1])


def pedal_resume_enabled(CP) -> bool:
  return bool(CP.alternativeExperience & ALTERNATIVE_EXPERIENCE.PEDAL_RESUME)


def apply_pedal_resume(CP, requested: bool) -> bool:
  """Set or clear the flag on a CarParams builder; returns whether it is set."""
  enabled = requested and pedal_resume_supported(CP)
  if enabled:
    CP.alternativeExperience |= ALTERNATIVE_EXPERIENCE.PEDAL_RESUME
  else:
    CP.alternativeExperience &= ~ALTERNATIVE_EXPERIENCE.PEDAL_RESUME
  return enabled
