"""Always-on lateral (steering.always_on): which vehicles support it, and the CarParams flag.

The choice is made once per vehicle session: card sets ALT_EXP_ALWAYS_ON_LATERAL in
CarParams.alternativeExperience before pandad configures panda safety, so a changed
setting applies from the next start.

KOVA kova_lfabtn_1208 (janpoo 12/08 17:40·18:03 A): the LFA button turns comma steering on and off whatever the
setting on the cars whose panda reads it (Hyundai/Kia/Genesis CAN FD): there the flag is set with the setting off too (the
same panda permission as with it on) together with CarParams.kovaFlags ALWAYS_ON_LATERAL_LFA_ONLY, and then a cruise engagement does
not engage always-on lateral (its steering ends with cruise). The setting only decides whether steering engaged with cruise
continues after cruise. CAN cars (hyundai, hyundaiLegacy) are unchanged: the flag only with the setting on.
KOVA kova_lfabtn_1208: CAN FD 차는 설정과 상관없이 LFA 버튼으로 콤마 조향을 켜고 끔(끔이면 비트 + LfaOnly 칸, 크루즈로 켠 조향은
크루즈와 같이 꺼짐). 설정은 '크루즈로 켠 조향을 크루즈가 꺼진 뒤에도 이어 갈지'만. CAN 차는 지금 그대로.

KOVA kova_teslaaolimpl_1210 (janpoo 12/10 17:44 'bfayers hw45 기준', 18:13 '상시조향 켬이 유지, 끔이 끔'): the Tesla Model Y HW4.5
(the Gen2 layout: CarParams.kovaFlags GEN2_LAYOUT with the panda tesla Gen2 param, not dashcam only) is supported too. The setting on
keeps the steering engaged with cruise after the brake or the stalk ends cruise, like the bfayers hw45 'remain active'; off is the
current behavior (the steering ends with cruise). The Tesla ends and pauses are in bridges/always_lateral_runtime.py.
KOVA kova_teslaaolimpl_1210: 테슬라 모델 Y HW4.5(Gen2 — kovaFlags GEN2_LAYOUT·판다 Gen2 값·대시캠 아님)도 지원. 켬 = 브레이크·휠로 TACC 가
꺼져도 조향 유지(bfayers 유지), 끔 = 지금 그대로(크루즈와 같이 꺼짐). 테슬라 끝·쉼은 bridges/always_lateral_runtime.py.
"""
from opendbc.car.hyundai.values import HyundaiFlags
from opendbc.car.tesla.values import TeslaKovaFlags, TeslaSafetyFlags  # KOVA kova_teslaaolimpl_1210
from opendbc.car.kova_flags import KovaFlags, kova_flags  # KOVA kova_adrvonly2_1210: CarParams.kovaFlags
from opendbc.safety import ALTERNATIVE_EXPERIENCE

ALWAYS_ON_STEERING_KEY = "steering.always_on"
# Panda safety modes whose steering checks and engagement (cruise, CAN FD LFA button) are covered
# by the always-on lateral safety tests.
SUPPORTED_SAFETY_MODELS = ("hyundai", "hyundaiLegacy", "hyundaiCanfd")
IGNORED_SAFETY_MODELS = ("noOutput", "silent")
# KOVA kova_teslaaolimpl_1210: the Tesla HW4.5 safety mode (tesla.h with the Gen2 param, covered by its always-on lateral tests)
# KOVA kova_teslaaolimpl_1210: 테슬라 HW4.5 안전 모드(tesla.h Gen2 값 — 항시 조향 판다 시험이 덮음)
TESLA_SUPPORTED_SAFETY_MODELS = ("tesla",)


def tesla_always_on_lateral(CP) -> bool:
  """KOVA kova_teslaaolimpl_1210: the Tesla Model Y HW4.5 (the Gen2 layout and the panda Gen2 param). KOVA: 테슬라 HW4.5(Gen2)"""
  return CP.brand == "tesla" and bool(kova_flags(CP) & TeslaKovaFlags.GEN2_LAYOUT) and len(CP.safetyConfigs) > 0 and \
    bool(CP.safetyConfigs[-1].safetyParam & TeslaSafetyFlags.GEN2_LAYOUT)


def always_on_lateral_supported(CP) -> bool:
  # KOVA kova_teslaaolimpl_1210: Hyundai as before, and the Tesla HW4.5 (Gen2) with its safety mode. KOVA: 현대 그대로 + 테슬라 HW4.5
  if CP.passive or CP.dashcamOnly or CP.notCar or len(CP.safetyConfigs) == 0:
    return False
  if CP.brand == "hyundai":
    supported_models = SUPPORTED_SAFETY_MODELS
  elif tesla_always_on_lateral(CP):
    supported_models = TESLA_SUPPORTED_SAFETY_MODELS
  else:
    return False
  models = [config.safetyModel for config in CP.safetyConfigs]
  return models[-1] in supported_models and all(model in IGNORED_SAFETY_MODELS for model in models[:-1]) and \
    CP.steerControlType in ("torque", "angle")


def lfa_button_engages(CP) -> bool:
  # panda safety reads the LFA button only on CAN FD
  return CP.brand == "hyundai" and bool(CP.flags & HyundaiFlags.CANFD)


def always_on_lateral_enabled(CP) -> bool:
  return bool(CP.alternativeExperience & ALTERNATIVE_EXPERIENCE.ALWAYS_ON_LATERAL)


def always_on_lateral_lfa_only(CP) -> bool:
  # KOVA kova_lfabtn_1208: the flag is set for the LFA button only (setting off, CAN FD): cruise does not engage always-on lateral
  # KOVA kova_lfabtn_1208: LFA 로만 켜는 차(설정 끔 CAN FD) — 크루즈 켜짐은 항시 조향을 켜지 않음
  # KOVA kova_adrvonly2_1210: the brand-independent KOVA flag in CarParams.kovaFlags (was CarParams.kovaAlwaysOnLateralLfaOnly)
  return bool(kova_flags(CP) & KovaFlags.ALWAYS_ON_LATERAL_LFA_ONLY)


def read_always_on_steering(store) -> bool:
  from openpilot.kovapilot.config.kova_params import KovaParamsError
  try:
    return store.values()[ALWAYS_ON_STEERING_KEY] == 1
  except (KovaParamsError, RuntimeError, KeyError):
    return False


def apply_always_on_lateral(CP, requested: bool) -> bool:
  """Set or clear the flag on a CarParams builder; returns whether it is set."""
  supported = always_on_lateral_supported(CP)
  # KOVA kova_lfabtn_1208 (janpoo 12/08 17:40·18:03 A): on an LFA button car the flag is set with the setting
  # off too, and kovaFlags ALWAYS_ON_LATERAL_LFA_ONLY tells selfdrived and the car controller that cruise does not engage it.
  # KOVA kova_lfabtn_1208: LFA 차(지원 ∧ CAN FD)는 설정 끔이어도 비트 켬 + LfaOnly 칸 켬, CAN 차는 지금처럼 설정 켬일 때만.
  lfa_only = supported and lfa_button_engages(CP) and not requested
  # KOVA kova_adrvonly2_1210 (janpoo 12/10 10:17 '가'·11:08 '추가 칸'·11:20): the mark is the brand-independent
  # CarParams.kovaFlags bit (written on every car, as the field was). KOVA kova_adrvonly2_1210: kovaFlags 칸의 브랜드 공통 비트(모든 차에 씀).
  lfa_bit = int(KovaFlags.ALWAYS_ON_LATERAL_LFA_ONLY)
  CP.kovaFlags = (kova_flags(CP) | lfa_bit) if lfa_only else (kova_flags(CP) & ~lfa_bit)
  enabled = (requested and supported) or lfa_only
  if enabled:
    CP.alternativeExperience |= ALTERNATIVE_EXPERIENCE.ALWAYS_ON_LATERAL
  else:
    CP.alternativeExperience &= ~ALTERNATIVE_EXPERIENCE.ALWAYS_ON_LATERAL
  return enabled
