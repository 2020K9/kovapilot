"""When a saved KovaParams value takes effect, for KovaLink: applyState and appliedValue (kova_settingsapply_1203).

janpoo 2026-12-03 21:43: what can change while driving changes at once, and what needs the next start says so. KovaLink
(kova_params_panel.dart _badges) shows '바로 적용됨' for (immediate, applied), '적용됨' for any other policy with applied,
'저장됨 · 적용 중' for applying, and '저장됨 · 다음 시동부터 적용' for pendingRestart or awaitingStart with an applied value
other than the saved one; without an applyState an immediate setting shows '저장값 · 적용 상태 확인 안 됨'.

Chosen once per vehicle session (SESSION_KEYS, and turning engagement.auto_cruise on): card sets the CarParams flags at
the start, before pandad configures the panda safety, and writes those CarParams (card.py). The value this session runs
is read back from them: the same value as saved is applied, another one pendingRestart. Offroad the next start applies the
saved value: awaitingStart, with the value of the last session (CarParams stays until the next start) as the applied value.
A car that cannot take the flag gets no applyState: the setting's dependency lines tell why.

Read again while running (applyPolicy immediate): the saved value is the applied value (janpoo 2026-12-03 22:27: no CPU to
read states for the display); how often each process reads it is in the setting's code (modeld and plannerd every second,
card every 0.1 s, the ui every 0.2 s, hardwared every 10 s).

Nothing here reads anything new for the display (parent note 22:31): the CarParams are read once per start
(SessionCarParams) and the flags parsed once per CarParams. kova_settingsapply2_1203 (바) (janpoo 2026-12-03 23:56 "차량
정보를 4번 읽는건 줄여줘"): the dependency conditions and the openpilot longitudinal capability (native_longitudinal.py) take
the same CarParams (SessionParams) and the same parse (parse_car_params), so a document reads no CarParams.
"""
from __future__ import annotations

from collections.abc import Callable
from dataclasses import dataclass
from functools import lru_cache
from typing import Any

ALWAYS_ON_KEY = "steering.always_on"
# KOVA kova_paramstree2_1208 (janpoo 12/08 13:33·15:46): the stock MAIN/LFA sync and the stock HDA road class have no setting
# (always on where the car takes them, card.py). KOVA kova_paramstree2_1208: 맞추기·일반도로 HDA 설정 은퇴 — 세션 키에서 뺌.
STOCK_HANDS_OFF_CLEAR_KEY = "steering.stock_hands_off_clear"
# KOVA kova_paramstree2_1208 (janpoo 12/08 15:54·16:18 B): the stock LFA green (kova_lfagreen3_1208) has no setting either.
# KOVA kova_paramstree2_1208: 순정 LFA 켜기 설정 은퇴 — 세션 키에서 뺌.
AUTO_BLINKER_KEY = "steering.auto_blinker"
AUTO_CRUISE_KEY = "engagement.auto_cruise"
# KOVA kova_ldwvib_1209 (janpoo 12/09 08:08): the lane departure haptic flag, chosen once per session (card). KOVA: 차선 이탈 진동
LANE_DEPARTURE_HAPTIC_KEY = "engagement.lane_departure_haptic"
# the settings card applies through CarParams flags once per session (card.py, before pandad sets the panda safety)
# KOVA kova_adrvonly2_1210 (janpoo 12/10 10:11·10:17 '가'): the labs switch steering.driver_blinker_adrv_hold (kova_adrvhold2_1209)
# is retired - card asks the 0x1EA hold with the automatic turn signal running 2 (no session key of its own).
# KOVA kova_adrvonly2_1210: 실험실 0x1EA 유지 스위치 은퇴 — 세션 키에서 뺌(자동 방향지시등 실제 값 2 로 card 가 정함).
SESSION_KEYS = (ALWAYS_ON_KEY, STOCK_HANDS_OFF_CLEAR_KEY, AUTO_BLINKER_KEY, LANE_DEPARTURE_HAPTIC_KEY)


@dataclass(frozen=True)
class SessionFlags:
  """What card chose for this vehicle session, from its CarParams."""
  takes: dict[str, bool]  # setting key -> this car and start take the flag (card's apply_* would set it)
  flag: dict[str, bool]  # setting key -> the flag is set in this session's CarParams
  auto_cruise_possible: bool  # selfdrived engages it: openpilot longitudinal, or the stock automatic cruise
  auto_cruise_takes: bool  # its panda flag is possible: pedal resume (openpilot longitudinal) or stock automatic cruise
  auto_cruise_flag: bool


def _session_flags(cp) -> SessionFlags:
  from opendbc.safety import ALTERNATIVE_EXPERIENCE as AE
  from openpilot.kovapilot.vehicle.always_lateral import always_on_lateral_supported
  from openpilot.kovapilot.vehicle.auto_blinker import FLAG as BLINKER_FLAG, session_supported as blinker_session_supported
  from openpilot.kovapilot.vehicle.pedal_resume import pedal_resume_supported
  from openpilot.kovapilot.vehicle.stock_auto_cruise import stock_auto_cruise_available
  from openpilot.kovapilot.vehicle.stock_hda_road import stock_hands_off_clear_available
  from openpilot.kovapilot.lateral.lane_departure_haptic import lane_departure_haptic_available  # KOVA kova_ldwvib_1209
  from opendbc.car.kova_flags import KovaFlags, kova_flags  # KOVA kova_adrvonly2_1210: CarParams.kovaFlags

  experience = int(cp.alternativeExperience)
  configs = list(cp.safetyConfigs)
  blinker = bool(configs) and str(configs[-1].safetyModel) == "hyundaiCanfd" and bool(configs[-1].safetyParam & BLINKER_FLAG)
  takes = {
    ALWAYS_ON_KEY: always_on_lateral_supported(cp),
    STOCK_HANDS_OFF_CLEAR_KEY: stock_hands_off_clear_available(cp),
    AUTO_BLINKER_KEY: blinker_session_supported(cp),
    LANE_DEPARTURE_HAPTIC_KEY: lane_departure_haptic_available(cp),  # KOVA kova_ldwvib_1209
  }
  flag = {
    # KOVA kova_lfabtn_1208 (janpoo 12/08 18:03 A): the LFA-only car has the flag with the setting off (the LFA button), the
    # applied setting is off there. KOVA kova_lfabtn_1208: LFA 로만 켜는 차는 비트가 있어도 적용 값 = 끔(저장값과 같게).
    # KOVA kova_adrvonly2_1210: the LFA-only mark is in CarParams.kovaFlags. KOVA kova_adrvonly2_1210: 그 표시는 kovaFlags 칸에.
    ALWAYS_ON_KEY: bool(experience & AE.ALWAYS_ON_LATERAL) and not bool(kova_flags(cp) & KovaFlags.ALWAYS_ON_LATERAL_LFA_ONLY),
    STOCK_HANDS_OFF_CLEAR_KEY: bool(experience & AE.STOCK_HANDS_OFF_CLEAR),
    AUTO_BLINKER_KEY: blinker,
    LANE_DEPARTURE_HAPTIC_KEY: bool(experience & AE.LANE_DEPARTURE_HAPTIC),  # KOVA kova_ldwvib_1209
  }
  # bridges/auto_engage_runtime.py AutoEngageRuntime: openpilot longitudinal engages, or the stock automatic cruise (the same
  # function as the condition autoCruiseCapable, config/setting_conditions.py)
  from openpilot.kovapilot.config.setting_conditions import auto_cruise_capable
  stock = stock_auto_cruise_available(cp)
  return SessionFlags(takes=takes, flag=flag,
                      auto_cruise_possible=auto_cruise_capable(cp),
                      auto_cruise_takes=pedal_resume_supported(cp) or stock,
                      auto_cruise_flag=bool(experience & (AE.PEDAL_RESUME | AE.STOCK_AUTO_CRUISE)))


@dataclass(frozen=True)
class ParsedCarParams:
  """What the gateway takes from one CarParams: card's choice for the session (None when unreadable) and the vehicle
  facts of the dependency conditions (native_longitudinal.VehicleFacts, None when the CarParams cannot be read)."""
  session: SessionFlags | None
  vehicle: Any


@lru_cache(maxsize=4)
def parse_car_params(raw: bytes) -> ParsedCarParams:
  """One parse of a CarParams for everything the gateway takes from it (kova_settingsapply2_1203 (바)). Unreadable bytes give
  no session and no vehicle facts, as before (session_flags None, every CarParams condition unknown)."""
  from capnp import KjException
  from opendbc.car.structs import car
  from openpilot.kovapilot.gateway.native_longitudinal import vehicle_facts

  try:
    with car.CarParams.from_bytes(raw) as cp:
      try:
        session = _session_flags(cp)
      except (ValueError, KjException, AttributeError, TypeError):
        session = None
      vehicle = vehicle_facts(cp)  # each of its reads guarded as the conditions guarded them (native_longitudinal.py)
  except (ValueError, KjException, AttributeError, TypeError):
    return ParsedCarParams(None, None)
  return ParsedCarParams(session, vehicle)


def session_flags(raw: bytes) -> SessionFlags | None:
  """The flags of the CarParams card wrote at this start (Params CarParams); None when unreadable."""
  return parse_car_params(raw).session


class SessionCarParams:
  """This vehicle session's CarParams flags, read once per start: again when offroad turns on or off, and onroad until
  card has written them (a few seconds after the start). provider() -> the raw CarParams or None."""

  def __init__(self, provider):
    self.provider = provider
    self.offroad: bool | None = None
    self.session: SessionFlags | None = None
    self.raw: bytes | None = None  # the CarParams read then (SessionParams gives them to the dependency conditions)
    self.reads = 0

  def get(self, offroad: bool) -> SessionFlags | None:
    if offroad != self.offroad or (not offroad and self.session is None):
      self.offroad = offroad
      self.reads += 1
      try:
        raw = self.provider()
      except Exception:
        raw = None
      self.raw = bytes(raw) if raw else None
      self.session = session_flags(self.raw) if self.raw else None
    return self.session


class SessionParams:
  """Params whose CarParams are this start's from SessionCarParams (kova_settingsapply2_1203 (바)): the dependency conditions
  and the openpilot longitudinal capability read them here, so a document reads none (the app reads them first,
  _with_device_state). Before any document they are read once here. Every other key comes from params."""

  def __init__(self, params, session: SessionCarParams, offroad: Callable[[], bool]):
    self.params = params
    self.session = session
    self.offroad = offroad

  def get(self, key, *args, **kwargs):
    if key == "CarParams":
      if self.session.offroad is None:
        self.session.get(bool(self.offroad()))
      return self.session.raw
    return self.params.get(key, *args, **kwargs)

  def get_bool(self, key, *args, **kwargs):
    return self.params.get_bool(key, *args, **kwargs)


def session_applied_value(key: str, value: Any, session: SessionFlags) -> Any:
  """The value this session runs for a SESSION_KEYS setting (the car takes its flag)."""
  flag = session.flag[key]
  if key == AUTO_BLINKER_KEY:
    # the panda flag makes the session light turn signals; 0, 1 and 2 then change at once (nav_blinker reads every second)
    return value if flag else 0
  return int(flag)


def _apply(setting: dict[str, Any], applied: Any, offroad: bool) -> None:
  setting["appliedValue"] = applied
  if offroad:
    setting["applyState"] = "awaitingStart"  # the next start applies the saved value
  else:
    setting["applyState"] = "applied" if applied == setting["value"] else "pendingRestart"


def apply_session_setting(setting: dict[str, Any], session: SessionFlags | None, offroad: bool,
                          conditions: dict[str, str] | None = None, visibility: str | None = None) -> None:
  key = setting["key"]
  if session is None:
    # no CarParams yet: after the device started, or this start before card wrote them
    setting["applyState"] = "awaitingStart"
    return
  if visibility is not None:
    # kova_settingsfix_1204: the one judgement (config/setting_conditions.py) says whether this car can take it; its
    # conditions are the functions card's apply_* use (always-on steering, hands-off clear, turn signal)
    if visibility == "unsupported":
      setting["applyStatus"] = "unsupported"  # KovaLink '미지원'
      return
    if not session.takes[key]:
      return  # a condition waits (openpilot longitudinal off or for the next start): the dependency lines tell why
    _apply(setting, session_applied_value(key, setting["value"], session), offroad)
    return
  if not session.takes[key]:
    # this car or start cannot take it: unsupported (KovaLink '미지원'), unless a condition it depends on waits for the
    # next start or is off (openpilot longitudinal): then the dependency line says why
    waits = any((conditions or {}).get(d.get("condition")) in ("pendingRestart", "unmet") for d in setting.get("dependencies", ()))
    if not waits:
      setting["applyStatus"] = "unsupported"
    return
  _apply(setting, session_applied_value(key, setting["value"], session), offroad)


def apply_auto_cruise(setting: dict[str, Any], session: SessionFlags | None, offroad: bool, visibility: str | None = None) -> None:
  """engagement.auto_cruise. Off applies at once (card reads it every 0.1 s, selfdrived every second). On needs the panda
  flag card sets at the start where the car takes one (pedal resume with openpilot longitudinal, the SET/MAIN copies
  with stock longitudinal: card.py, bridges/auto_engage_runtime.py), so without it on applies from the next start."""
  if session is None:
    setting["applyState"] = "awaitingStart"
    return
  # kova_settingsfix_1204: the condition autoCruiseCapable of the one judgement (the same auto_cruise_possible)
  if (visibility == "unsupported") if visibility is not None else not session.auto_cruise_possible:
    setting["applyStatus"] = "unsupported"
    return
  value = setting["value"]
  if value == 1 and session.auto_cruise_takes:
    applied = int(session.auto_cruise_flag)
  else:
    applied = value
  _apply(setting, applied, offroad)


def apply_immediate_setting(setting: dict[str, Any]) -> None:
  """Read again while running: the saved value is the applied one (no reads for the display)."""
  setting["appliedValue"] = setting["value"]
  setting["applyState"] = "applied"
