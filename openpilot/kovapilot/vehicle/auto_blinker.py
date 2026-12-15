"""Automatic turn signal panda flag (steering.auto_blinker), chosen once per vehicle session.

card sets HyundaiSafetyFlags.CANFD_SPAS_BLINKER on the Hyundai CAN-FD safety config before pandad configures panda safety,
only on cars that take a turn signal in the parking ECU's SPAS frames (CarParams.kovaFlags SPAS_BLINKER, opendbc
car/hyundai/spas_blinker.py) and only with the setting on (1 or 2). Without the flag panda passes no SPAS frame and opendbc
sends none. Turning the setting on applies from the next start; turning it off stops the requests at once (modeld reads the
setting every second, nav_blinker.NavBlinker), the flag stays until the next start.
"""
from opendbc.car.hyundai.values import HyundaiSafetyFlags
from openpilot.kovapilot.navigation.nav_blinker import MODE_TURN, nav_blinker_output_supported, read_auto_blinker
from openpilot.kovapilot.navigation.nav_blinker import MODE_LANE, read_auto_blinker_running  # KOVA kova_adrvonly2_1210

IGNORED_SAFETY_MODELS = ("noOutput", "silent")
FLAG = HyundaiSafetyFlags.CANFD_SPAS_BLINKER.value
# KOVA kova_adrvhold2_1209 (janpoo 12/09 23:24 ㉠A·㉡A·㉢A): the driver's turn signal hold by the camera ADRV_0x1ea
# (kova_adrvonly2_1210: no switch - with the automatic turn signal running 2 on the cars that take it), set with FLAG only.
# KOVA kova_adrvhold2_1209: 운전자 깜빡이 0x1EA 유지 비트(깜빡이 비트와 같이만).
ADRV_HOLD_FLAG = HyundaiSafetyFlags.CANFD_ADRV_BLINK_HOLD.value


def session_supported(CP) -> bool:
  if CP.passive or CP.dashcamOnly or CP.notCar or len(CP.safetyConfigs) == 0 or not nav_blinker_output_supported(CP):
    return False
  models = [config.safetyModel for config in CP.safetyConfigs]
  return models[-1] == "hyundaiCanfd" and all(model in IGNORED_SAFETY_MODELS for model in models[:-1])


def read_auto_blinker_mode(params) -> int:
  return read_auto_blinker(params)


def apply_auto_blinker(CP, mode: int) -> bool:
  """Set or clear the panda flag on a CarParams builder; returns whether it is set."""
  enabled = mode >= MODE_TURN and session_supported(CP)
  if len(CP.safetyConfigs) and CP.safetyConfigs[-1].safetyModel == "hyundaiCanfd":
    # other safety models use this bit for their own flags: only the Hyundai CAN-FD config is touched
    config = CP.safetyConfigs[-1]
    config.safetyParam = (config.safetyParam | FLAG) if enabled else (config.safetyParam & ~FLAG)
  return enabled


def adrv_blinker_hold_supported(CP) -> bool:
  """KOVA kova_adrvhold2_1209 (janpoo 12/09 23:24 ㉠A·㉡A·㉢A): the car takes the driver's turn signal hold by the
  camera ADRV_0x1ea (condition adrvBlinkerHold, card apply_adrv_blinker_hold, gateway/apply_states.py): a car whose turn signal
  openpilot lights (session_supported) with Hyundai CAN FD angle steering and camera SCC. The camera ADRV_0x1ea itself is not in
  CarParams: the car controller holds by it only while that frame is fresh, SPAS otherwise (opendbc carcontroller.py).
  KOVA kova_adrvhold2_1209: 깜빡이를 켤 수 있는 현대·기아 CAN FD 각도 조향·카메라 SCC 차(카메라 0x1EA 는 차 쪽이 그때그때 봄).
  KOVA kova_adrvonly2_1210 (janpoo 12/10 10:11·10:17 '가') 1: and only where this start's fingerprint showed the camera ADRV_0x1ea
  with 32 bytes (CarParams.kovaFlags CANFD_ADRV_HOLD_FP, opendbc interface.py); elsewhere the driver's turn signal is not held.
  KOVA kova_adrvonly2_1210: 그리고 시동 지문에 카메라 0x1EA 32 B 가 보인 차만(아니면 운전자 깜빡이 유지 안 함)."""
  from opendbc.car.hyundai.values import HyundaiFlags, HyundaiKovaFlags
  from opendbc.car.kova_flags import kova_flags
  flags = int(getattr(CP, "flags", 0))
  # KOVA kova_adrvonly2_1210 (janpoo 12/10 10:17 '가'·11:08 '추가 칸'·11:20): angle steering is a KOVA flag in CarParams.kovaFlags.
  # KOVA kova_adrvonly2_1210: 각도 조향은 우리 표시칸 kovaFlags 에서 읽음.
  return (session_supported(CP) and bool(kova_flags(CP) & HyundaiKovaFlags.CANFD_ANGLE_STEERING) and
          bool(flags & HyundaiFlags.CANFD_CAMERA_SCC) and bool(kova_flags(CP) & HyundaiKovaFlags.CANFD_ADRV_HOLD_FP))


def read_adrv_blinker_hold(params, CP) -> bool:
  """KOVA kova_adrvonly2_1210 (janpoo 12/10 10:11·10:17 '가') 3 (card): the hold by 0x1EA is asked for this start: the automatic
  turn signal runs 2 on this car (read_auto_blinker_running, the one judgement of the definition); apply_adrv_blinker_hold then
  sets the flag only on a car that takes it and with FLAG. KOVA kova_adrvonly2_1210: 자동 방향지시등이 이 차에서 실제로 2 이면."""
  return read_auto_blinker_running(params, CP) == MODE_LANE


def apply_adrv_blinker_hold(CP, requested: bool) -> bool:
  """KOVA kova_adrvhold2_1209: set or clear ADRV_HOLD_FLAG on a CarParams builder after apply_auto_blinker (only with FLAG set
  and on a car that takes it); returns whether it is set."""
  if not len(CP.safetyConfigs) or CP.safetyConfigs[-1].safetyModel != "hyundaiCanfd":
    return False
  config = CP.safetyConfigs[-1]
  enabled = bool(requested) and adrv_blinker_hold_supported(CP) and bool(config.safetyParam & FLAG)
  config.safetyParam = (config.safetyParam | ADRV_HOLD_FLAG) if enabled else (config.safetyParam & ~ADRV_HOLD_FLAG)
  return enabled
