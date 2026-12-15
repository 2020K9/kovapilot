"""Stock HDA road class and stock hands-off warning panda flags, chosen once per vehicle session.

card sets the flags in CarParams.alternativeExperience before pandad configures panda safety (pandad sets the alternative
experience before the safety mode), so a changed setting applies from the next start.
- ALT_EXP STOCK_HDA_ROAD (KOVA kova_paramstree2_1208, janpoo 12/08 13:33:17 and 15:46:24: always on with the stock HDA sync,
  no user setting - the former steering.stock_hda_road_override is retired). The Hyundai CAN FD angle steering controller
  with openpilot longitudinal sends the navigation road info 0x4A3 to the stock camera with the highway road class
  (opendbc/car/hyundai/stock_hda_road.py). Never with stock longitudinal.
  KOVA kova_paramstree2_1208: 일반도로에서도 순정 HDA 는 설정 없이 늘 켬(맞추기와 같이).
- steering.stock_hands_off_clear (default on): ALT_EXP STOCK_HANDS_OFF_CLEAR. While openpilot steers, the stock camera
  LFA 0x12A goes to the car without the hands-off sound and warning.
Off: nothing is sent, as before.
- The road class copy is also on with the kept camera (kova_camhda_1129, janpoo 11/29 22:15 "일반 도로에서도 main 활성 상태면
  hda가 켜져야 해", 23:33): with the stock HDA sync flag (steering.stock_hda_sync) opendbc keeps the camera MAIN and LFA on while
  openpilot runs (stock_hda_sync.py KEEP_CAMERA_HDA), and the camera fills its rear cells only with MAIN, LFA and road class 1
  (kova_lcfollow_1129). Since kova_paramstree2_1208 card sets the road class with the sync at every start (keep_camera_hda_road
  still tells what the kept camera wants).
"""
from opendbc.car.hyundai.stock_hda_road import stock_hands_off_clear_supported, stock_hda_road_supported
from opendbc.car.hyundai.stock_hda_sync import KEEP_CAMERA_HDA
from opendbc.safety import ALTERNATIVE_EXPERIENCE

STOCK_HANDS_OFF_CLEAR_KEY = "steering.stock_hands_off_clear"
IGNORED_SAFETY_MODELS = ("noOutput", "silent")


def _session_supported(CP) -> bool:
  if CP.passive or CP.dashcamOnly or CP.notCar or len(CP.safetyConfigs) == 0:
    return False
  models = [config.safetyModel for config in CP.safetyConfigs]
  return models[-1] == "hyundaiCanfd" and all(model in IGNORED_SAFETY_MODELS for model in models[:-1])


def _read(store, key) -> bool:
  from openpilot.kovapilot.config.kova_params import KovaParamsError
  try:
    return store.values()[key] == 1
  except (KovaParamsError, RuntimeError, KeyError, OSError):
    return False


def read_stock_hands_off_clear(store) -> bool:
  return _read(store, STOCK_HANDS_OFF_CLEAR_KEY)


def _apply(CP, enabled, flag) -> bool:
  if enabled:
    CP.alternativeExperience |= flag
  else:
    CP.alternativeExperience &= ~flag
  return enabled


def keep_camera_hda_road(CP) -> bool:
  """The kept camera wants the road class copy: KEEP_CAMERA_HDA and the stock HDA sync flag already set on CP."""
  return bool(KEEP_CAMERA_HDA and CP.alternativeExperience & ALTERNATIVE_EXPERIENCE.STOCK_HDA_SYNC)


def stock_hda_road_available(CP) -> bool:
  """This car and start take the stock HDA road class flag (apply_stock_hda_road; also read by gateway/apply_states.py)."""
  return _session_supported(CP) and stock_hda_road_supported(CP)


def stock_hands_off_clear_available(CP) -> bool:
  """This car and start take the stock hands-off warning flag (apply_stock_hands_off_clear; gateway/apply_states.py)."""
  return _session_supported(CP) and stock_hands_off_clear_supported(CP)


def apply_stock_hda_road(CP, requested: bool) -> bool:
  """Set or clear the flag on a CarParams builder; returns whether it is set."""
  return _apply(CP, requested and stock_hda_road_available(CP), ALTERNATIVE_EXPERIENCE.STOCK_HDA_ROAD)


def apply_stock_hands_off_clear(CP, requested: bool) -> bool:
  """Set or clear the flag on a CarParams builder; returns whether it is set."""
  return _apply(CP, requested and stock_hands_off_clear_available(CP), ALTERNATIVE_EXPERIENCE.STOCK_HANDS_OFF_CLEAR)
