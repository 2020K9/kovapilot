"""Stock HDA sync panda flag (ALT_EXP_STOCK_HDA_SYNC), chosen once per vehicle session.

card sets the flag in CarParams.alternativeExperience before pandad configures panda safety, at every start where the car
takes it (KOVA kova_paramstree2_1208, janpoo 12/08 13:33:17 and 15:46:24: always on, no user setting - the former
steering.stock_hda_sync, default on, is retired; the car decides as it did with it saved on). With the flag, the
Hyundai CAN FD angle steering controller presses MAIN or LFA towards the stock camera so the camera keeps its own
MAIN and LFA in step with openpilot (opendbc/car/hyundai/stock_hda_sync.py), and panda allows only those presses.
A car or start that does not take it (stock longitudinal, another platform): nothing is pressed, as before.
KOVA kova_paramstree2_1208: 순정 MAIN·LFA 맞추기는 설정 없이 지원 차에서 늘 켬(옛 설정 켬과 같은 판단).
"""
from opendbc.car.hyundai.stock_hda_sync import stock_hda_sync_supported as vehicle_supported
from opendbc.safety import ALTERNATIVE_EXPERIENCE

IGNORED_SAFETY_MODELS = ("noOutput", "silent")


def stock_hda_sync_supported(CP) -> bool:
  if CP.passive or CP.dashcamOnly or CP.notCar or len(CP.safetyConfigs) == 0 or not vehicle_supported(CP):
    return False
  models = [config.safetyModel for config in CP.safetyConfigs]
  return models[-1] == "hyundaiCanfd" and all(model in IGNORED_SAFETY_MODELS for model in models[:-1])


def apply_stock_hda_sync(CP, requested: bool) -> bool:
  """Set or clear the flag on a CarParams builder; returns whether it is set."""
  enabled = requested and stock_hda_sync_supported(CP)
  if enabled:
    CP.alternativeExperience |= ALTERNATIVE_EXPERIENCE.STOCK_HDA_SYNC
  else:
    CP.alternativeExperience &= ~ALTERNATIVE_EXPERIENCE.STOCK_HDA_SYNC
  return enabled
