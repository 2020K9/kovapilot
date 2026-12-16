"""Validated KOVA settings catalog and revisioned runtime value storage."""

from __future__ import annotations

import contextlib
from copy import deepcopy
import json
import math
import os
from pathlib import Path
from threading import RLock
from typing import Any, Protocol


KOVA_PARAMS_KEY = "KovaParams"
# janpoo 11/29: the automatic engagement is now automatic cruise (10-Rules/FEATURE_DEFINITIONS.md in the vault), with a new
# key; the old value is not carried over (set it again), the old key is retired.
AUTO_CRUISE_KEY = "engagement.auto_cruise"
AUTO_ENGAGE_RETIRED_KEY = "engagement.auto_engage"
BRIGHTNESS_MODE_KEY = "display.onroad_brightness_mode"
BRIGHTNESS_MODE_AUTO, BRIGHTNESS_MODE_AUTO_DARK, BRIGHTNESS_MODE_FIXED = range(3)
_LEGACY_BRIGHTNESS_MODES = {
  "auto": BRIGHTNESS_MODE_AUTO, "auto_dark": BRIGHTNESS_MODE_AUTO_DARK, "fixed": BRIGHTNESS_MODE_FIXED,
}
CURVE_SLOWDOWN_KEY = "cruise.curve_slowdown"
NAV_TURN_SLOWDOWN_KEY = "cruise.nav_turn_slowdown"
CAMERA_PROFILE_KEY = "navigation.speed_camera_profile"
# KOVA kova_mobilecam_1215 (janpoo 12/15 07:46:12 'A', 08:48:34 '2. A', 09:31:09 '추천대로햐'): the app's mobile speed cameras
# (TMAP type 7) slowed for like the fixed ones by the camera profile (navcamd, kova_navi_udp.mobile_as_camera), off by default.
# KOVA: 이동식 카메라 감속 칸(기본 끔) — 켜면 앱의 이동식(7)도 고정식처럼.
MOBILE_CAMERA_KEY = "navigation.mobile_camera_slowdown"
# KOVA kova_paramstree_1208 (janpoo 12/08 13:01:07, 13:33:17 3-2 A, 3-3 A): retired - the road limit slowdown of the sync 2 follows
# the driving personality (personality_weights.ROAD_LIMIT_PROFILE); the key stays for RETIRED_KEYS (a saved value is not read).
# KOVA: 은퇴 — 동기화 2 의 도로 제한 감속은 주행 성향 칸을 따름. 저장값은 안 읽고 다음 쓰기에서 지움.
ROAD_LIMIT_PROFILE_KEY = "navigation.road_speed_limit_profile"
# KOVA kova_paramstree2_1208 (janpoo 12/08 13:33:17 'the stock MAIN/LFA sync out of the user settings, always on in the code',
# 15:46:24): retired - card turns the stock camera MAIN/LFA sync and the stock HDA road class on at every start where the car
# takes them (card.py); a saved value is not read and is dropped at the next write, the settings import skips it.
# KOVA kova_paramstree2_1208: 은퇴 — 순정 MAIN·LFA 맞추기·일반도로 HDA 는 설정 없이 지원 차에서 늘 켬. 저장값은 안 읽고 다음 쓰기에서 지움.
STOCK_HDA_SYNC_RETIRED_KEY = "steering.stock_hda_sync"
STOCK_HDA_ROAD_RETIRED_KEY = "steering.stock_hda_road_override"
# KOVA kova_paramstree2_1208 (janpoo 12/08 15:54, 16:18:29 'B'): retired - card turns the stock LFA green on at every start where
# the car takes it (CAN FD angle steering), as with it saved on; a saved value is not read and is dropped at the next write.
# KOVA kova_paramstree2_1208: 은퇴 — 콤마 조향 중 순정 LFA 켜기는 설정 없이 지원 차에서 늘 켬. 저장값은 안 읽고 다음 쓰기에서 지움.
STOCK_LFA_GREEN_RETIRED_KEY = "steering.stock_lfa_green"
# KOVA kova_frontcell_1209 (janpoo 12/09 14:01 '차로의 차량 존재 여부를 더하자·차선 카메라 제거'): retired - the lane line camera (process
# kovalaned, kova_laneguardfix_1203) is removed and the navigation outermost lane always blocks the automatic start; a saved
# value (the janpoo comma has 2) is not read and is dropped at the next write, the settings import skips it.
# KOVA kova_frontcell_1209: 은퇴 — 차선 카메라 뺌, 저장값(장푸님 차 2)은 안 읽고 다음 쓰기에서 지움.
LANE_CAMERA_RETIRED_KEY = "steering.lane_camera_nav_edge"
# KOVA kova_adrvonly2_1210 (janpoo 12/10 10:11·10:17 '가'): retired - the driver's turn signal hold goes by the camera 0x1EA on
# every car whose start fingerprint shows it (no switch), elsewhere it does not run; a saved value is not read and is dropped at
# the next write, the settings import skips it.
# KOVA kova_adrvonly2_1210: 은퇴 — 0x1EA 가 보인 차는 늘 0x1EA 로 유지(스위치 없음), 아닌 차는 유지 안 함. 저장값은 안 읽고 다음 쓰기에서 지움.
ADRV_BLINKER_HOLD_RETIRED_KEY = "steering.driver_blinker_adrv_hold"
# kova_limitsync_1203 (janpoo 12/03 20:18): the road speed limit sync (card). KOVA kova_limitlower_1208 (janpoo 12/08 20:11:50,
# 20:16:59 '1. A 2. A'): now 0 off / 1 on = lower only under a new key; the old key (0 off, 1 raise only, 2 raise and lower)
# moves to it (RENAMED_KEYS: 2 on, 1 and 0 off).
# KOVA: 도로 제한 속도 동기화 — 끔·켬(내리기만) 새 키, 옛 키 값은 옮김(옛 2 → 켬, 옛 1·0 → 끔).
ROAD_LIMIT_SYNC_KEY = "navigation.road_speed_limit_lower"
ROAD_LIMIT_SYNC_OLD_KEY = "navigation.road_speed_limit_sync"
SPEED_BUMP_PROFILE_KEY = "navigation.speed_bump_profile"
CRUISE_SYNC_KEY = "cruise.accelerator_sync"
CRUISE_SYNC_SHADOW_KEY = "cruise.accelerator_sync_stock_shadow"
# KOVA kova_paramstree_1208 (janpoo 12/08 12:48:24 decision 6): the labs switch; the settings under it (now the stock ACC sync
# diagnostics) are shown and run only while it is on (a setting dependency, config/setting_conditions.py).
# KOVA: 실험실 스위치 — 그 밑 설정(지금은 순정 ACC 동기화 진단)은 켜져 있을 때만 보이고 돎.
LABS_ENABLED_KEY = "labs.enabled"
LEGACY_PARAM_KEYS = {
  CRUISE_SYNC_KEY: "CruiseAcceleratorSync",
  CRUISE_SYNC_SHADOW_KEY: "CruiseAcceleratorSyncStockShadow",
}
LANE_CHANGE_MODE_KEY = "steering.lane_change_mode"
# Settings replaced by a new key: when the new key has no saved value yet, the saved old value moves to it through the
# map (other values: the new default), then the old key is dropped as a retired one. steering.auto_lane_change
# 0 (stock nudge) / 1 (automatic) became steering.lane_change_mode 1 (on steering input) / 2 (automatic), so a saved
# choice keeps its behaviour; 0 (off) is new.
RENAMED_KEYS = {
  "steering.auto_lane_change": (LANE_CHANGE_MODE_KEY, {0: 1, 1: 2}),
  # navigation.auto_blinker 0 (off) / 1 (on, forks and exits; never available, no car could turn the signal on) became
  # steering.auto_blinker 0 (off) / 1 (navigation turns and forks) / 2 (and lane changes), janpoo 2026-11-30 10:57
  "navigation.auto_blinker": ("steering.auto_blinker", {0: 0, 1: 1}),
  # KOVA kova_limitlower_1208 (janpoo 12/08 20:16:59 '2. A'): the road speed limit sync 0 off / 1 raise only / 2 raise and lower
  # became 0 off / 1 on (lower only): 2 moves to on, 1 and 0 to off (no raise any more).
  # KOVA: 옛 2(올리고 내리기) → 켬, 옛 1(올리기만)·0 → 끔.
  ROAD_LIMIT_SYNC_OLD_KEY: (ROAD_LIMIT_SYNC_KEY, {0: 0, 1: 0, 2: 1}),
}
# Settings that were removed from the catalog. A saved value is ignored when read and dropped when the store is next
# initialized or written. cruise.lead_restart_response: following a stopped lead away now follows the driving
# personality (kovapilot/config/personality_weights.py). navigation.road_speed_limit_profile (kova_paramstree_1208): the road
# limit slowdown of the sync 2 follows the driving personality too, nothing carried over (janpoo 12/08 13:01:07).
# KOVA: 도로 제한속도 프로필 키 은퇴(저장값 옮기기 0).
RETIRED_KEYS = frozenset({"cruise.lead_restart_response", "steering.trailer_mode", AUTO_ENGAGE_RETIRED_KEY, ROAD_LIMIT_PROFILE_KEY,
                          STOCK_HDA_SYNC_RETIRED_KEY, STOCK_HDA_ROAD_RETIRED_KEY, STOCK_LFA_GREEN_RETIRED_KEY,  # KOVA kova_paramstree2_1208
                          LANE_CAMERA_RETIRED_KEY,  # KOVA kova_frontcell_1209
                          ADRV_BLINKER_HOLD_RETIRED_KEY,  # KOVA kova_adrvonly2_1210
                          *RENAMED_KEYS})
CATALOG_PATH = Path(__file__).with_name("kova_params.json")
# KOVA kova_drive10_1216 (janpoo 12/16 21:35:54 '3.A'): the schema next to the catalog; both files make the stamp of the checked
# catalog (load_bundled_catalog). KOVA: 검사한 카탈로그 도장에 같이 넣는 스키마 파일.
SCHEMA_PATH = Path(__file__).with_name("kova_params.schema.json")
# kova_settingsfix_1204 (janpoo 12/04 11:15, 13:47, 13:54): kova_params.json is the one definition of every setting. A setting
# with "storage" is kept outside the KovaParams store (a stock Params key the gateway reads and writes: openpilot
# longitudinal, automatic updates); every other one is a KovaParams value.
OFF_NONE = "none"  # offValue of a choice that is never off (display settings)
# KOVA kova_kovaweb_1216 (janpoo 12/16 09:06 '설정의 특정에 따라 재부팅 후 적용 즉시적용만 구분', 09:16 plan 4 '실시간 적용이 검증된 항목만
# 즉시 반영하며 그 외에는 다음 부팅의 후보 값으로 원자적으로 저장'): when a value saved from kovaweb takes effect. immediate: saved as the value,
# its readers take it while running. reboot: saved as the reserved value (KovaParams "pending", the same file and revision), put in
# place once, all together, at the next boot (initialize_storage, before the manager starts any reader); immediateValues of a
# reboot setting (its off value where the readers stop at once) are saved as the value. Saving never restarts anything.
# KOVA: 즉시 = 값으로 저장, 재부팅 후 = 예약값(같은 파일·revision) → 다음 부팅 때 한 번에.
APPLY_TIMINGS = ("immediate", "reboot")
WEB_ONLY_FIELDS = ("applyTiming", "immediateValues")  # not in the KovaLink document (its JSON stays as it was)
PENDING = "pending"
# KOVA kova_kovaweb_1216_fix1 (고침 4): the journal of a boot apply of reserved values kept in stock Params keys (a file next to
# the Params folder, written at once - no new stock Params key), and the KovaParams field naming the journal an apply finished.
APPLY_JOURNAL = "kova_params_apply.json"
APPLIED = "appliedJournal"
# the risks a KovaLink client on the same Wi-Fi may save (gateway app.py LOCAL_NETWORK_WRITE_RISKS; the settings import
# takes the same, kova_settingsfix_1204)
APP_WRITE_RISKS = frozenset(("display", "comfort", "behavior", "control"))


def stored_in_kova_params(setting: dict[str, Any]) -> bool:
  """The setting's value is kept in the KovaParams store (no "storage" of its own)."""
  return "storage" not in setting


def kova_params_settings(catalog: dict[str, Any]) -> list[dict[str, Any]]:
  """The settings of a catalog that the KovaParams store keeps, in catalog order."""
  return [setting for setting in catalog["settings"] if stored_in_kova_params(setting)]


_bundled_cache: tuple[tuple[int, int, int] | None, dict[str, Any]] | None = None
_bundled_lock = RLock()


def bundled_setting(key: str) -> dict[str, Any]:
  """A copy of one setting of the bundled catalog (read again only when kova_params.json changed)."""
  global _bundled_cache
  with _bundled_lock:
    try:
      st = CATALOG_PATH.stat()
      stamp = (st.st_ino, st.st_mtime_ns, st.st_size)
    except OSError:
      stamp = None
    if _bundled_cache is None or stamp is None or _bundled_cache[0] != stamp:
      _bundled_cache = (stamp, {setting["key"]: setting for setting in load_bundled_catalog()["settings"]})
    return deepcopy(_bundled_cache[1][key])


def _migrate_renamed(values: dict[str, Any]) -> dict[str, Any]:
  values = dict(values)
  for old, (new, mapping) in RENAMED_KEYS.items():
    if old in values and new not in values:
      old_value = int(values[old]) if type(values[old]) is bool else values[old]
      if type(old_value) is int and old_value in mapping:
        values[new] = mapping[old_value]
  return values


class KovaParamsError(ValueError):
  pass


class KovaParamsValidationError(KovaParamsError):
  pass


class KovaParamsRevisionConflict(KovaParamsError):
  pass


class KovaParamsApplyPolicyError(KovaParamsError):
  pass


class KovaParamsReadOnlyError(KovaParamsError):
  pass


class KovaParamsApplyFailed(KovaParamsError):
  """KOVA kova_kovaweb_1216_fix1: the reserved values were not applied at this boot (put back, kept for the next one) - or, when
  putting back failed too, a stock key and KovaParams disagree until the next boot (unresolved: apply_problem)."""


# KOVA kova_kovaweb_1216_fix3 ([검토 고침 S4]): why a save did not go through (the kovaweb answer 503 save_failed carries it):
# notSaved - the value reads back as it was (nothing changed) · notReadBack - it could not be read back (not known) ·
# putBackFailed - an outside value (DisableUpdates) changed and could not be put back while the revision did not move.
# KOVA: 저장 실패 까닭 — 안 써짐 · 다시 못 읽음 · 곁일을 못 되돌림.
WRITE_FAILED_REASONS = ("notSaved", "notReadBack", "putBackFailed")


class KovaParamsWriteFailed(OSError):
  """KOVA kova_kovaweb_1216_fix3 ([검토 고침 S1·S4], 비서실장님 12/16 19:47 e56ef65ef 검토): a write that does not read back. The stock
  Params.put returns without writing on an I/O error (common/params.cc gives -1, params_c.cc passes it on, params.py drops it -
  last_error is set only for a C++ exception), so a write is taken as done only when it reads back. An OSError, like the
  errors of a write that raised."""

  def __init__(self, message: str, reason: str = "notSaved") -> None:
    super().__init__(message)
    self.reason = reason if reason in WRITE_FAILED_REASONS else "notReadBack"


def put_verified(put, read, expected: Any, what: str) -> None:
  """KOVA kova_kovaweb_1216_fix3: put(), then read() - what the readers read - must give expected. Whether put() raised does not
  decide it: a put that raised but reads back is written (an error after it landed), one that returned but does not read back is
  not (KovaParamsWriteFailed); when nothing landed the put's own error is raised (as before).
  KOVA: 쓰고 곧바로 리더가 읽는 길로 다시 읽어 판정 — 예외 여부는 판정에 안 씀."""
  error = None
  try:
    put()
  except Exception as exc:
    error = exc
  try:
    now = read()
  except Exception as exc:
    raise KovaParamsWriteFailed(f"{what}: written, but it cannot be read back", "notReadBack") from (error or exc)
  if now == expected:
    return
  if error is not None:
    raise error
  raise KovaParamsWriteFailed(f"{what}: not written (it reads back as before)", "notSaved")


def _fsync_dir(path: Path) -> None:
  with contextlib.suppress(OSError):
    fd = os.open(path, os.O_RDONLY)
    try:
      os.fsync(fd)
    finally:
      os.close(fd)


def _write_journal(path: Path, value: dict[str, Any]) -> None:
  """At once: a temporary file synced, then renamed over the journal."""
  tmp = path.with_name(f".{path.name}.tmp")
  with open(tmp, "w", encoding="utf-8") as f:
    json.dump(value, f, sort_keys=True)
    f.flush()
    os.fsync(f.fileno())
  os.replace(tmp, path)
  _fsync_dir(path.parent)


def _journal_item(item: Any) -> bool:
  return (isinstance(item, dict) and {"old", "new"} <= set(item) and
          all(item[side] is None or type(item[side]) is int for side in ("old", "new")))


def _read_journal(path: Path) -> dict[str, Any] | None:
  """None: no journal. {"broken": True}: one that cannot be read - empty, not JSON, a read error, or not the shape the boot apply
  writes (KOVA kova_kovaweb_1216_fix3 [검토 고침 S3]: id, and old and new of every stock key)."""
  try:
    value = json.loads(path.read_text(encoding="utf-8"))
  except (FileNotFoundError, NotADirectoryError):
    return None
  except (OSError, ValueError):
    return {"broken": True}
  if (isinstance(value, dict) and isinstance(value.get("id"), str) and isinstance(value.get("stock"), dict) and
      all(isinstance(key, str) and _journal_item(item) for key, item in value["stock"].items())):
    return value
  return {"broken": True}


def _journal_exists(path: Path) -> bool:
  """KOVA kova_kovaweb_1216_fix3: the journal file is there (a path that cannot be looked at counts as there)."""
  try:
    os.lstat(path)
  except (FileNotFoundError, NotADirectoryError):
    return False
  except OSError:
    return True
  return True


def _remove_journal(path: Path) -> None:
  path.unlink(missing_ok=True)
  _fsync_dir(path.parent)


def _problem(state: str) -> dict[str, Any]:
  """KOVA kova_kovaweb_1216_fix3 ([검토 고침 S3]): an apply_problem() without settings to name - journalUnreadable (the journal is
  there and cannot be read) or unverified (a store or a stock key cannot be read back)."""
  return {"state": state, "keys": []}


class KovaParamsBackend(Protocol):
  def get(self, key: str) -> Any: ...
  def put(self, key: str, value: Any, block: bool = False) -> None: ...


class ParamsKovaParamsBackend:
  def __init__(self, params: Any | None = None) -> None:
    if params is None:
      from openpilot.common.params import Params
      params = Params()
    self._params = params

  def get(self, key: str) -> Any:
    return self._params.get(key)

  def put(self, key: str, value: Any, block: bool = False) -> None:
    self._params.put(key, value, block=block)

  def legacy_bool(self, key: str) -> bool | None:
    legacy_key = LEGACY_PARAM_KEYS.get(key)
    return self._params.get(legacy_key) if legacy_key is not None else None

  def has_saved_settings(self) -> bool:
    return Path(self._params.get_param_path(KOVA_PARAMS_KEY)).exists()

  def put_storage(self, setting: dict[str, Any], value: Any) -> None:
    """KOVA kova_kovaweb_1216: a reserved value of a setting kept in a stock Params key, put there at boot."""
    storage = setting["storage"]
    self._params.put_bool(storage["param"], (value == 0) if storage.get("inverted", False) else (value == 1), block=True)

  def get_storage(self, setting: dict[str, Any]) -> int:
    """KOVA kova_kovaweb_1216_fix1: the value in effect in a setting's stock Params key (what its reader - card - sees)."""
    storage = setting["storage"]
    stored = bool(self._params.get_bool(storage["param"]))
    return int(not stored) if storage.get("inverted", False) else int(stored)

  def journal_path(self) -> Path:
    """KOVA kova_kovaweb_1216_fix1: the boot apply journal, next to the Params folder (/data/params)."""
    return Path(self._params.get_param_path(KOVA_PARAMS_KEY)).parent.parent / APPLY_JOURNAL


# KOVA kova_drive10_1216 (janpoo 12/16 21:35:54 '3.A'): the bundled catalog as checked, kept with the stamp of its files (path,
# inode, mtime_ns, size of kova_params.json and of the schema). Every KovaParamsStore() read the catalog and ran the whole check
# again (plannerd reads settings every frame), and with gc off in the realtime processes the check's leftovers grew plannerd by
# about 1.2 MB a minute on the car (00000828, 66 -> 236 MB). The same stamp: a copy of what was checked, no check; another stamp
# (or none): read and checked again, an invalid catalog raises as before (never kept). The saved values (Params) are read every
# time as before. KOVA: 검사한 카탈로그를 파일 도장과 기억 — 같으면 사본만, 바뀌면(도장 없으면) 다시 읽고 검사, 설정 값은 매번 읽음.
_checked_catalog: tuple[tuple[Any, ...], dict[str, Any]] | None = None
_checked_lock = RLock()


def _catalog_files_stamp() -> tuple[Any, ...] | None:
  """(path, inode, mtime_ns, size) of the catalog and of the schema; None when the catalog cannot be seen (a missing schema
  counts as a stamp of its own)."""
  stamps: list[tuple[Any, ...]] = []
  for path in (CATALOG_PATH, SCHEMA_PATH):
    try:
      st = path.stat()
    except OSError:
      if path == CATALOG_PATH:
        return None
      stamps.append((str(path), None))
      continue
    stamps.append((str(path), st.st_ino, st.st_mtime_ns, st.st_size))
  return tuple(stamps)


def load_bundled_catalog() -> dict[str, Any]:
  global _checked_catalog
  with _checked_lock:
    stamp = _catalog_files_stamp()
    if stamp is not None and _checked_catalog is not None and _checked_catalog[0] == stamp:
      return deepcopy(_checked_catalog[1])
    with CATALOG_PATH.open(encoding="utf-8") as catalog_file:
      catalog = json.load(catalog_file)
    validate_catalog(catalog)
    for setting in catalog["settings"]:
      if setting["type"] not in ("integer", "number", "enum") or any(type(option) is not int for option in setting.get("options", [])):
        raise KovaParamsValidationError(f"bundled setting {setting['key']} must have numeric values")
    _validate_bundled_definition(catalog)
    _checked_catalog = (stamp, deepcopy(catalog)) if stamp is not None else None
    return catalog


def _validate_bundled_definition(catalog: dict[str, Any]) -> None:
  """kova_settingsfix_1204: what the bundled catalog must say of every setting (a test catalog may leave it out): the
  KovaLink status row title and off value (no list in the gateway any more), the condition table, and an off value for
  every setting with a condition (a hidden setting is off on the car too)."""
  if not isinstance(catalog.get("conditions"), list):
    raise KovaParamsValidationError("bundled catalog needs the conditions table")
  for setting in catalog["settings"]:
    key = setting["key"]
    if "statusTitle" not in setting or "offValue" not in setting:
      raise KovaParamsValidationError(f"bundled setting {key} needs statusTitle and offValue")
    if (setting.get("dependencies") or setting.get("optionRequires")) and setting["offValue"] == OFF_NONE:
      raise KovaParamsValidationError(f"bundled setting {key} has conditions and needs an off value")
    if not isinstance(setting.get("readers"), list) or not setting["readers"]:
      raise KovaParamsValidationError(f"bundled setting {key} needs the modules that read it (readers)")
    # KOVA kova_kovaweb_1216: every setting says when a saved value takes effect; what needs the next start or Park is reboot
    timing = setting.get("applyTiming")
    if timing not in APPLY_TIMINGS:
      raise KovaParamsValidationError(f"bundled setting {key} needs applyTiming immediate or reboot")
    if timing == "immediate" and (setting["applyPolicy"] != "immediate" or setting.get("savePolicy", "legacy") == "parked"):
      raise KovaParamsValidationError(f"bundled setting {key} is not applied at once, its applyTiming is reboot")


def _validate_localized_text(value: Any, locales: set[str], field: str) -> None:
  if not isinstance(value, dict) or not value:
    raise KovaParamsValidationError(f"{field} must be a non-empty localized object")
  if not locales.issubset(value) or any(not isinstance(value[locale], str) or not value[locale] for locale in locales):
    raise KovaParamsValidationError(f"{field} must contain non-empty text for every locale")


def _is_number(value: Any) -> bool:
  return type(value) in (int, float) and math.isfinite(value)


def _enum_contains(options: Any, value: Any) -> bool:
  # Exact type match: JSON true must not select option 1, and 1.0 must not select 1.
  return isinstance(options, list) and any(type(option) is type(value) and option == value for option in options)


def _validate_value(setting: dict[str, Any], value: Any) -> None:
  setting_type = setting["type"]
  valid = {
    "boolean": type(value) is bool,
    "integer": type(value) is int,
    "number": _is_number(value),
    "string": isinstance(value, str),
    "enum": _enum_contains(setting.get("options"), value),
  }.get(setting_type, False)
  if not valid:
    raise KovaParamsValidationError(f"invalid value for {setting['key']}: expected {setting_type}")
  if setting_type in ("integer", "number"):
    minimum = setting.get("minimum")
    maximum = setting.get("maximum")
    if (minimum is not None and value < minimum) or (maximum is not None and value > maximum):
      raise KovaParamsValidationError(f"value out of range for {setting['key']}: allowed {minimum}..{maximum}")


def _validate_constraints(setting: dict[str, Any], locales: set[str]) -> None:
  key = setting["key"]
  setting_type = setting.get("type")
  if "control" in setting and (setting["control"] != "switch" or setting_type != "enum" or
                                not all(_enum_contains(setting.get("options"), option) for option in (0, 1)) or
                                len(setting["options"]) != 2):
    raise KovaParamsValidationError(f"switch control for {key} requires integer options 0 and 1")
  if setting_type in ("integer", "number"):
    bound_type_ok = (lambda bound: type(bound) is int) if setting_type == "integer" else _is_number
    for field in ("minimum", "maximum"):
      if field in setting and not bound_type_ok(setting[field]):
        raise KovaParamsValidationError(f"{field} for {key} must be a finite {setting_type}")
    if "minimum" in setting and "maximum" in setting and setting["minimum"] > setting["maximum"]:
      raise KovaParamsValidationError(f"minimum for {key} must not exceed maximum")
    if "step" in setting and (not bound_type_ok(setting["step"]) or setting["step"] <= 0):
      raise KovaParamsValidationError(f"step for {key} must be a positive {setting_type}")
    if "unit" in setting:
      _validate_localized_text(setting["unit"], locales, f"setting {key} unit")
  elif any(field in setting for field in ("minimum", "maximum", "step", "unit")):
    raise KovaParamsValidationError(f"numeric constraints are only valid for integer or number settings: {key}")

  if setting_type == "enum":
    options = setting.get("options")
    if not isinstance(options, list) or not options or any(type(option) not in (str, int) for option in options):
      raise KovaParamsValidationError(f"options for {key} must be a non-empty string or integer array")
    if len({(type(option), option) for option in options}) != len(options):
      raise KovaParamsValidationError(f"options for {key} must be unique")
    option_titles = setting.get("optionTitles")
    if option_titles is not None:
      if not isinstance(option_titles, dict) or set(option_titles) != {str(option) for option in options}:
        raise KovaParamsValidationError(f"optionTitles for {key} must title every option")
      for option, title in option_titles.items():
        _validate_localized_text(title, locales, f"setting {key} option {option} title")
  elif "options" in setting or "optionTitles" in setting:
    raise KovaParamsValidationError(f"options are only valid for enum settings: {key}")


def _validate_dependency(dependency: Any, key: str, by_key: dict[str, dict[str, Any]], locales: set[str],
                         conditions: set[str] | None, field: str) -> None:
  if not isinstance(dependency, dict):
    raise KovaParamsValidationError(f"invalid {field} for {key}")
  _validate_localized_text(dependency.get("title"), locales, f"{field} title for {key}")
  if set(dependency) - {"condition", "setting", "equals", "in", "title"}:
    raise KovaParamsValidationError(f"unknown {field} field for {key}")
  if "condition" in dependency:
    condition, linked_setting = dependency["condition"], dependency.get("setting")
    if (not isinstance(condition, str) or not condition or "equals" in dependency or "in" in dependency or
        ("setting" in dependency and (not isinstance(linked_setting, str) or not linked_setting or linked_setting == key))):
      raise KovaParamsValidationError(f"invalid condition {field} for {key}")
    if conditions is not None and condition not in conditions:
      raise KovaParamsValidationError(f"unknown condition {condition} for {key}")
    if conditions is not None and "setting" in dependency and linked_setting not in by_key:
      raise KovaParamsValidationError(f"condition {condition} of {key} names an unknown setting")
    return
  linked_setting = dependency.get("setting")
  if not isinstance(linked_setting, str) or linked_setting == key or linked_setting not in by_key:
    raise KovaParamsValidationError(f"invalid setting {field} for {key}")
  if ("equals" in dependency) == ("in" in dependency):
    raise KovaParamsValidationError(f"setting {field} for {key} needs equals or in")
  if "equals" in dependency:
    _validate_value(by_key[linked_setting], dependency.get("equals"))
  else:
    values = dependency["in"]
    if not isinstance(values, list) or not values or len({(type(v), v) for v in values}) != len(values):
      raise KovaParamsValidationError(f"setting {field} for {key} needs unique values in")
    for value in values:
      _validate_value(by_key[linked_setting], value)


def _validate_dependencies(settings: list[dict[str, Any]], locales: set[str], conditions: set[str] | None = None) -> None:
  by_key = {setting["key"]: setting for setting in settings}
  parents: dict[str, set[str]] = {}
  for key, setting in by_key.items():
    dependencies = setting.get("dependencies", [])
    if not isinstance(dependencies, list):
      raise KovaParamsValidationError(f"dependencies for {key} must be an array")
    for dependency in dependencies:
      _validate_dependency(dependency, key, by_key, locales, conditions, "dependency")
    option_requires = setting.get("optionRequires", {})
    if not isinstance(option_requires, dict):
      raise KovaParamsValidationError(f"optionRequires for {key} must be an object")
    options = {str(option) for option in setting.get("options", [])}
    for option, rule in option_requires.items():
      if option not in options or not isinstance(rule, dict) or set(rule) != {"requires", "fallback"}:
        raise KovaParamsValidationError(f"invalid optionRequires {option} for {key}")
      if not isinstance(rule["requires"], list) or not rule["requires"]:
        raise KovaParamsValidationError(f"optionRequires {option} for {key} needs requires")
      for dependency in rule["requires"]:
        _validate_dependency(dependency, key, by_key, locales, conditions, "option requirement")
      _validate_value(setting, rule["fallback"])
      if str(rule["fallback"]) == option or str(rule["fallback"]) in option_requires:
        raise KovaParamsValidationError(f"optionRequires {option} for {key} needs a fallback without conditions")
    linked = [d.get("setting") for d in dependencies if "condition" not in d]
    linked += [d.get("setting") for rule in option_requires.values() for d in rule["requires"] if "condition" not in d]
    parents[key] = {setting_key for setting_key in linked if setting_key}
  # no setting may depend on itself through others (a loop could never be shown)
  done: set[str] = set()

  def visit(key: str, path: tuple[str, ...]) -> None:
    if key in path:
      raise KovaParamsValidationError(f"setting dependencies form a loop: {' -> '.join((*path, key))}")
    if key in done:
      return
    for parent in parents.get(key, ()):
      visit(parent, (*path, key))
    done.add(key)

  try:
    for key in by_key:
      visit(key, ())
  finally:
    # KOVA kova_drive10_1216 (janpoo 12/16 21:35:54 '3.A'): visit refers to itself through its closure cell, a cycle only the garbage
    # collector frees - off in openpilot's realtime processes (common/realtime.py), so every check stayed. KOVA: visit 고리 끊기.
    visit = None


def _validate_conditions(catalog: dict[str, Any], locales: set[str]) -> set[str] | None:
  """The optional condition table (kova_settingsfix_1204); None when the catalog has none (any condition id then)."""
  if "conditions" not in catalog:
    return None
  table = catalog["conditions"]
  if not isinstance(table, list):
    raise KovaParamsValidationError("catalog conditions must be an array")
  ids: set[str] = set()
  for condition in table:
    if not isinstance(condition, dict) or not isinstance(condition.get("id"), str) or not condition["id"] or condition["id"] in ids:
      raise KovaParamsValidationError("condition ids must be unique strings")
    if set(condition) - {"id", "title", "guide", "restartGuide", "unsupportedReason"}:
      raise KovaParamsValidationError(f"unknown field in condition {condition['id']}")
    for field in ("title", "guide", "unsupportedReason"):
      _validate_localized_text(condition.get(field), locales, f"condition {condition['id']} {field}")
    if "restartGuide" in condition:
      _validate_localized_text(condition["restartGuide"], locales, f"condition {condition['id']} restartGuide")
    ids.add(condition["id"])
  return ids


def _validate_definition_fields(setting: dict[str, Any], locales: set[str]) -> None:
  """Optional fields of kova_settingsfix_1204: statusTitle, offValue, errorValue, storage, readers."""
  key = setting["key"]
  if "statusTitle" in setting:
    _validate_localized_text(setting["statusTitle"], locales, f"setting {key} statusTitle")
  if "offValue" in setting and setting["offValue"] != OFF_NONE:
    _validate_value(setting, setting["offValue"])
  if "errorValue" in setting:
    _validate_value(setting, setting["errorValue"])
  if "storage" in setting:
    storage = setting["storage"]
    if (not isinstance(storage, dict) or storage.get("kind") != "params" or not isinstance(storage.get("param"), str) or
        not storage["param"] or set(storage) - {"kind", "param", "inverted"} or type(storage.get("inverted", False)) is not bool):
      raise KovaParamsValidationError(f"invalid storage for {key}")
  if "readers" in setting:
    readers = setting["readers"]
    if not isinstance(readers, list) or any(not isinstance(r, str) or not r for r in readers) or len(set(readers)) != len(readers):
      raise KovaParamsValidationError(f"readers for {key} must be unique module names")
  if "applyTiming" in setting and setting["applyTiming"] not in APPLY_TIMINGS:
    raise KovaParamsValidationError(f"invalid applyTiming for {key}")
  if "immediateValues" in setting:
    values = setting["immediateValues"]
    if setting.get("applyTiming") != "reboot" or not isinstance(values, list) or not values or len({(type(v), v) for v in values}) != len(values):
      raise KovaParamsValidationError(f"immediateValues for {key} need applyTiming reboot and unique values")
    for value in values:
      _validate_value(setting, value)


def _validate_bundles(catalog: dict[str, Any], group_ids: set[str], locales: set[str]) -> None:
  """Optional bundles: settings with the same bundleId are drawn as one item; each keeps its own value."""
  bundles = catalog.get("bundles", [])
  if not isinstance(bundles, list):
    raise KovaParamsValidationError("catalog bundles must be an array")
  bundle_groups: dict[str, str] = {}
  for bundle in bundles:
    if not isinstance(bundle, dict) or not isinstance(bundle.get("id"), str) or not bundle["id"] or bundle["id"] in bundle_groups:
      raise KovaParamsValidationError("bundle ids must be unique strings")
    if bundle.get("groupId") not in group_ids:
      raise KovaParamsValidationError(f"unknown group for bundle {bundle['id']}")
    if "order" in bundle and type(bundle["order"]) is not int:
      raise KovaParamsValidationError(f"order for bundle {bundle['id']} must be an integer")
    _validate_localized_text(bundle.get("title"), locales, f"bundle {bundle['id']} title")
    _validate_localized_text(bundle.get("description"), locales, f"bundle {bundle['id']} description")
    bundle_groups[bundle["id"]] = bundle["groupId"]
  members = dict.fromkeys(bundle_groups, 0)
  for setting in catalog["settings"]:
    if "bundleId" not in setting:
      continue
    bundle_id = setting["bundleId"]
    if bundle_id not in bundle_groups:
      raise KovaParamsValidationError(f"unknown bundle for {setting['key']}")
    if bundle_groups[bundle_id] != setting["groupId"]:
      raise KovaParamsValidationError(f"bundle {bundle_id} and {setting['key']} must share a group")
    members[bundle_id] += 1
  if any(count == 0 for count in members.values()):
    raise KovaParamsValidationError("every bundle needs at least one setting")


def validate_catalog(catalog: Any) -> None:
  if not isinstance(catalog, dict) or catalog.get("schemaVersion") != 1:
    raise KovaParamsValidationError("catalog schemaVersion must be 1")
  locales_value = catalog.get("locales")
  if not isinstance(locales_value, list) or not locales_value or any(not isinstance(locale, str) for locale in locales_value):
    raise KovaParamsValidationError("catalog locales must be a non-empty string array")
  locales = set(locales_value)
  if len(locales) != len(locales_value) or catalog.get("defaultLocale") not in locales:
    raise KovaParamsValidationError("catalog locales must be unique and include defaultLocale")

  groups = catalog.get("groups")
  settings = catalog.get("settings")
  if not isinstance(groups, list) or not isinstance(settings, list):
    raise KovaParamsValidationError("catalog groups and settings must be arrays")
  group_ids: set[str] = set()
  for group in groups:
    if not isinstance(group, dict) or not isinstance(group.get("id"), str) or group["id"] in group_ids:
      raise KovaParamsValidationError("group ids must be unique strings")
    group_ids.add(group["id"])
    _validate_localized_text(group.get("title"), locales, f"group {group['id']} title")
    _validate_localized_text(group.get("description"), locales, f"group {group['id']} description")

  setting_keys: set[str] = set()
  for setting in settings:
    if not isinstance(setting, dict) or not isinstance(setting.get("key"), str) or setting["key"] in setting_keys:
      raise KovaParamsValidationError("setting keys must be unique strings")
    setting_keys.add(setting["key"])
    if setting.get("groupId") not in group_ids:
      raise KovaParamsValidationError(f"unknown group for {setting['key']}")
    if setting.get("access") not in ("readOnly", "readWrite"):
      raise KovaParamsValidationError(f"invalid access for {setting['key']}")
    if setting.get("applyPolicy") not in ("immediate", "offroad", "parked", "restart"):
      raise KovaParamsValidationError(f"invalid applyPolicy for {setting['key']}")
    if setting.get("savePolicy", "legacy") not in ("legacy", "anytime", "parked"):
      raise KovaParamsValidationError(f"invalid savePolicy for {setting['key']}")
    if setting.get("availability") not in ("available", "pendingConsumer", "unsupported"):
      raise KovaParamsValidationError(f"invalid availability for {setting['key']}")
    _validate_localized_text(setting.get("title"), locales, f"setting {setting['key']} title")
    _validate_localized_text(setting.get("description"), locales, f"setting {setting['key']} description")
    _validate_constraints(setting, locales)
    _validate_value(setting, setting.get("defaultValue"))
    _validate_definition_fields(setting, locales)
  _validate_dependencies(settings, locales, _validate_conditions(catalog, locales))
  _validate_bundles(catalog, group_ids, locales)


class KovaParamsStore:
  def __init__(self, backend: KovaParamsBackend, catalog: dict[str, Any] | None = None) -> None:
    self._backend = backend
    if catalog is not None:
      self._catalog = deepcopy(catalog)
      validate_catalog(self._catalog)
    else:  # KOVA kova_drive10_1216: the bundled one is checked in load_bundled_catalog (once per file stamp). KOVA: 묶음 카탈로그는 도장마다 한 번
      self._catalog = load_bundled_catalog()
    # the values this store keeps: every setting without a storage of its own (kova_settingsfix_1204)
    self._settings = {setting["key"]: setting for setting in kova_params_settings(self._catalog)}
    # KOVA kova_kovaweb_1216: every setting of the definition (a reserved value may be one with a storage of its own)
    self._all = {setting["key"]: setting for setting in self._catalog["settings"]}
    self._lock = RLock()

  def _default_state(self) -> dict[str, Any]:
    return {
      "schemaVersion": self._catalog["schemaVersion"],
      "revision": 0,
      "values": {key: setting["defaultValue"] for key, setting in self._settings.items()},
    }

  def _read_state(self) -> dict[str, Any] | None:
    state = self._backend.get(KOVA_PARAMS_KEY)
    if state is None:
      return None
    if not isinstance(state, dict) or state.get("schemaVersion") != self._catalog["schemaVersion"]:
      raise KovaParamsValidationError("stored KovaParams has an unsupported schemaVersion")
    revision = state.get("revision")
    values = state.get("values")
    if isinstance(values, dict) and not RETIRED_KEYS.isdisjoint(values):
      values = {key: value for key, value in _migrate_renamed(values).items() if key not in RETIRED_KEYS}
      state = {**state, "values": values}
    if type(revision) is not int or revision < 0 or not isinstance(values, dict) or not set(values).issubset(self._settings):
      raise KovaParamsValidationError("stored KovaParams has an invalid revision or value set")
    state = deepcopy(state)
    if PENDING in state:
      state[PENDING] = self._valid_pending(state[PENDING])
    return state

  def _valid_pending(self, pending: Any) -> dict[str, Any]:
    """KOVA kova_kovaweb_1216: the reserved values that are still valid (an unknown key or a bad value is never applied)."""
    if not isinstance(pending, dict):
      return {}
    kept = {}
    for key, value in pending.items():
      setting = self._all.get(key)
      if setting is None or setting.get("access") != "readWrite":
        continue
      try:
        _validate_value(setting, value)
      except KovaParamsValidationError:
        continue
      kept[key] = value
    return kept

  def _stored_retired_keys(self) -> bool:
    state = self._backend.get(KOVA_PARAMS_KEY)
    values = state.get("values") if isinstance(state, dict) else None
    return isinstance(values, dict) and not RETIRED_KEYS.isdisjoint(values)

  def _journal(self) -> Path | None:
    path = getattr(self._backend, "journal_path", None)
    return path() if callable(path) else None

  def initialize_storage(self) -> None:
    """Persist numeric settings before the manager starts their consumers.

    KOVA kova_kovaweb_1216: also the boot hook of the reserved values (applyTiming reboot): they become the values here, all in
    one write with the next revision, before any reader starts (manager_init calls this once per boot); a reserved value of a
    setting with its own storage goes to its stock Params key.
    KOVA kova_kovaweb_1216_fix1 (고침 4, 비서실장님 12/16 재현): the readers that start after this see one bundle - all old
    values or all new ones. Everything is worked out and checked first (no write). A reserved value of a stock key is written
    behind a journal (its old and new value, written at once before the first stock write); then the stock keys, then
    KovaParams (the next revision, no pending, the journal's id), then the journal goes. A failed write puts the stock keys back
    to their old values - KovaParams and its pending as they were, the next boot tries again - and raises
    KovaParamsApplyFailed (manager_init logs it and goes on, unchanged). A journal an earlier boot left (it stopped in the
    middle) is finished first: its old values are the ones put back. Unresolved: when putting back fails too, a stock key
    keeps its new value beside the old KovaParams until the next boot (the journal stays; apply_problem() and the log say so).
    KOVA kova_kovaweb_1216_fix3 ([검토 고침 S1·S2·S3], 비서실장님 12/16 19:47 e56ef65ef 검토 — Params.put returns without writing on an I/O
    error): no write here is taken as done until it reads back. Each write - the journal, a stock key, KovaParams, putting a
    stock key back - is read back at once the way its readers read it (Params.get_bool, Params.get), raised or not
    (put_verified). After a write that does not read back both stores are read again and decide: new and new - done (also an
    error after it landed); KovaParams not new - the stock keys go back to their old values and are read again: old and old -
    the next boot tries again (pending kept), anything else - the journal stays (apply_problem() is not None). The journal goes
    only once new and new or old and old has read back; its removal is checked too (a journal that stays is finished by the
    next boot). A journal that cannot be read (empty, not JSON, not the shape written here, a read error) is kept until this
    boot has put the reserved values in place forward and read them back new (its old values are not known, so old and old
    does not count); until then apply_problem() says journalUnreadable.
    KOVA: 쓰기마다 곧바로 다시 읽어 판정(예외 여부는 판정에 안 씀) · 새·새 또는 옛·옛이 읽힌 뒤에만 일지 지움 · 깨진 일지는 앞으로 끝내
    새·새가 읽힐 때만 지움.
    KOVA: 예약 반영 = 검사 먼저 → 일지 → 순정 키 → KovaParams → 일지 지움 · 실패면 옛 값으로 · 되돌리기도 실패면 미해결(표시)."""
    with self._lock:
      journal = self._journal()
      left = _read_journal(journal) if journal is not None else None
      unreadable = left is not None and bool(left.get("broken"))  # KOVA kova_kovaweb_1216_fix3 [검토 고침 S3]
      before = deepcopy(self._backend.get(KOVA_PARAMS_KEY))  # KOVA kova_kovaweb_1216_fix3: KovaParams as stored (old and old)
      state = self._read_state()
      changed = state is None or self._stored_retired_keys()
      if state is None:
        if isinstance(self._backend, ParamsKovaParamsBackend) and self._backend.has_saved_settings():
          raise KovaParamsValidationError("stored KovaParams could not be decoded")
        state = {"schemaVersion": self._catalog["schemaVersion"], "revision": 0, "values": {}}
      values = state["values"]
      # an apply an earlier boot left unfinished: its old values are the ones to keep or go back to
      unfinished = {} if left is None or unreadable or state.get(APPLIED) == left.get("id") else left["stock"]
      pending = state.pop(PENDING, None)
      stock = {}  # setting key -> the value its stock key gets
      if pending is not None:
        changed = True
        state["revision"] += 1
        for key, value in pending.items():
          if key in self._settings:
            values[key] = value
          elif hasattr(self._backend, "put_storage"):
            stock[key] = value
      for key, item in unfinished.items():  # no longer reserved: back to the value before that apply
        if key not in stock and key in self._all and isinstance(item, dict) and item.get("old") is not None:
          stock[key] = item["old"]
      for key, setting in self._settings.items():
        value = values.get(key, setting["defaultValue"])
        saved_camera = values.get(CAMERA_PROFILE_KEY)
        if key == SPEED_BUMP_PROFILE_KEY and key not in values.keys() and type(saved_camera) is int:
          # Speed bumps used to follow the camera profile: keep that until the driver changes it.
          value = saved_camera
        if key not in values and isinstance(self._backend, ParamsKovaParamsBackend):
          legacy = self._backend.legacy_bool(key)
          if legacy is not None:
            value = legacy
        if setting.get("control") == "switch" and type(value) is bool:
          value = int(value)
        elif key == BRIGHTNESS_MODE_KEY and type(value) is str:
          value = _LEGACY_BRIGHTNESS_MODES.get(value, value)
        _validate_value(setting, value)
        if key not in values or type(values[key]) is not type(value):
          values[key] = value
          changed = True
      old = {}
      for key in stock:
        item = unfinished.get(key)
        if isinstance(item, dict) and item.get("old") is not None:
          old[key] = item["old"]
        elif hasattr(self._backend, "get_storage"):
          old[key] = self._backend.get_storage(self._all[key])
        else:
          old[key] = None
      if stock and journal is not None and not unreadable:
        state[APPLIED] = os.urandom(8).hex()
        entry = {"id": state[APPLIED], "stock": {key: {"old": old[key], "new": value} for key, value in stock.items()}}
        # KOVA kova_kovaweb_1216_fix3: the journal reads back before the first stock write (nothing written when it does not)
        try:
          put_verified(lambda: _write_journal(journal, entry), lambda: _read_journal(journal), entry, APPLY_JOURNAL)
        except Exception as exc:
          raise KovaParamsApplyFailed(f"reserved values not applied at this boot (the journal did not read back): {exc}") from exc
        changed = True
      written = []
      try:
        for key, value in stock.items():
          written.append(key)
          self._put_stock(key, value)
        if changed:
          put_verified(lambda: self._backend.put(KOVA_PARAMS_KEY, state, block=True), lambda: self._backend.get(KOVA_PARAMS_KEY),
                       state, KOVA_PARAMS_KEY)
      except Exception as exc:
        # KOVA kova_kovaweb_1216_fix3: both stores read again decide (not the error)
        if changed and self._reads_kova(state):
          pass  # KovaParams new: it is written only after every stock key read back new - done (an error after it landed)
        else:
          stuck = []
          for key in reversed(written):
            try:
              if old[key] is None:
                raise KovaParamsApplyFailed(f"no old value of {key}")
              self._put_stock(key, old[key])
            except Exception:
              stuck.append(key)
          old_old = self._reads_stock({key: old[key] for key in stock}) and (not changed or self._reads_kova(before))
          if old_old and not unreadable:
            if journal is not None and (stock or left is not None):
              self._drop_journal(journal)
            raise KovaParamsApplyFailed(f"reserved values not applied at this boot (put back, kept for the next): {exc}") from exc
          if unreadable:
            raise KovaParamsApplyFailed(f"the apply journal cannot be read and the reserved values did not read back new (kept): {exc}") from exc
          names = ", ".join(sorted(stuck or stock)) or "-"
          raise KovaParamsApplyFailed(f"reserved values half applied or not read back: {names} (the journal stays): {exc}") from exc
      if journal is not None and (stock or left is not None):
        self._drop_journal(journal)

  def _put_stock(self, key: str, value: Any) -> None:
    """KOVA kova_kovaweb_1216_fix3: a stock key written and read back the way its reader (card: Params.get_bool) reads it."""
    setting = self._all[key]
    if hasattr(self._backend, "get_storage"):
      put_verified(lambda: self._backend.put_storage(setting, value), lambda: self._backend.get_storage(setting), value,
                   setting["storage"]["param"])
    else:  # a backend without get_storage (tests): written as before
      self._backend.put_storage(setting, value)

  def _reads_stock(self, expected: dict[str, Any]) -> bool:
    """KOVA kova_kovaweb_1216_fix3: every stock key reads back as expected (a read error or no way to read: no)."""
    if expected and not hasattr(self._backend, "get_storage"):
      return False
    try:
      return all(value is not None and self._backend.get_storage(self._all[key]) == value for key, value in expected.items())
    except Exception:
      return False

  def _reads_kova(self, expected: Any) -> bool:
    """KOVA kova_kovaweb_1216_fix3: KovaParams reads back as expected (a read error: no)."""
    try:
      return self._backend.get(KOVA_PARAMS_KEY) == expected
    except Exception:
      return False

  def _drop_journal(self, journal: Path) -> bool:
    """KOVA kova_kovaweb_1216_fix3: the journal removed and looked for again (True: gone). One that stays is finished by the next
    boot (apply_problem() says what it says until then)."""
    with contextlib.suppress(Exception):
      _remove_journal(journal)
    return not _journal_exists(journal)

  def apply_problem(self) -> dict[str, Any] | None:
    """KOVA kova_kovaweb_1216_fix1 (고침 4): an apply of reserved values that did not finish (None: none) - 'mixed' with the
    stock keys that hold the new value beside the old KovaParams now (the unresolved case), else 'unfinished'.
    KOVA kova_kovaweb_1216_fix3 ([검토 고침 S3]): None only when there is no journal or KovaParams names it finished - a
    journal that cannot be read is journalUnreadable and a store or stock key that cannot be read is unverified (_problem),
    never shown as fine. KOVA: 깨진 일지·못 읽음도 문제로(숨기지 않음)."""
    journal = self._journal()
    if journal is None or not _journal_exists(journal):
      return None
    left = _read_journal(journal)
    if left is None:
      return None
    if left.get("broken"):
      return _problem("journalUnreadable")
    with self._lock:
      try:
        state = self._read_state()
      except Exception:
        return _problem("unverified")
    if state is not None and state.get(APPLIED) == left.get("id"):
      return None
    mixed = []
    for key, item in left["stock"].items():
      setting = self._all.get(key)
      if setting is None or not hasattr(self._backend, "get_storage"):
        return _problem("unverified")
      try:
        now = self._backend.get_storage(setting)
      except Exception:
        return _problem("unverified")
      if item.get("new") != item.get("old") and now == item.get("new"):
        mixed.append(key)
    return {"state": "mixed" if mixed else "unfinished", "keys": sorted(mixed)}

  def _load_state(self) -> dict[str, Any]:
    state = self._read_state()
    if state is None:
      return self._default_state()
    for key, value in state["values"].items():
      _validate_value(self._settings[key], value)
    return {**state, "values": self._default_state()["values"] | state["values"]}

  def values(self) -> dict[str, Any]:
    with self._lock:
      return self._load_state()["values"]

  def catalog(self) -> dict[str, Any]:
    """A copy of the whole definition this store checks against (also the settings with a storage of their own)."""
    return deepcopy(self._catalog)

  def document(self) -> dict[str, Any]:
    with self._lock:
      state = self._load_state()
      document = deepcopy(self._catalog)
      document["revision"] = state["revision"]
      # a setting with its own storage is added by its owner (the gateway: openpilot longitudinal, automatic updates)
      document["settings"] = kova_params_settings(document)
      for setting in document["settings"]:
        setting["value"] = state["values"][setting["key"]]
        setting["applyStatus"] = setting["availability"]
        for field in WEB_ONLY_FIELDS:  # KOVA kova_kovaweb_1216: KovaLink's document stays as it was
          setting.pop(field, None)
      return document

  # ---- KOVA kova_kovaweb_1216: kovaweb saves (no vehicle condition; reboot settings reserved) ----
  def web_state(self) -> dict[str, Any]:
    """revision, values and the reserved values (pending) as saved now."""
    with self._lock:
      state = self._load_state()
      return {"revision": state["revision"], "values": state["values"], PENDING: dict(state.get(PENDING) or {})}

  def pending(self) -> dict[str, Any]:
    return self.web_state()[PENDING]

  def _web_setting(self, key: str, value: Any) -> dict[str, Any]:
    setting = self._all.get(key)
    if setting is None:
      raise KovaParamsValidationError(f"unknown setting: {key}")
    if setting["access"] != "readWrite":
      raise KovaParamsReadOnlyError(f"setting is read-only: {key}")
    _validate_value(setting, value)
    return setting

  def _write(self, expected_revision: int, change) -> dict[str, Any]:
    if type(expected_revision) is not int or expected_revision < 0:
      raise KovaParamsValidationError("expected_revision must be a non-negative integer")
    with self._lock:
      state = self._load_state()
      if state["revision"] != expected_revision:
        raise KovaParamsRevisionConflict(f"revision conflict: expected {expected_revision}, current {state['revision']}")
      pending = dict(state.get(PENDING) or {})
      change(state, pending)
      if pending:
        state[PENDING] = pending
      else:
        state.pop(PENDING, None)
      state["revision"] += 1
      # KOVA kova_kovaweb_1216_fix3 ([검토 고침 S4]): the save stands only once KovaParams reads back as written - one that does not
      # (Params.put returned without writing) is a failed save (KovaParamsWriteFailed, kovaweb 503) with the revision not moved
      put_verified(lambda: self._backend.put(KOVA_PARAMS_KEY, state, block=True), lambda: self._backend.get(KOVA_PARAMS_KEY), state,
                   KOVA_PARAMS_KEY)
      return self.web_state()

  def save_now(self, key: str, value: Any, expected_revision: int) -> dict[str, Any]:
    """An immediate value (or an immediateValue of a reboot setting): the value, a reservation of the key goes."""
    setting = self._web_setting(key, value)
    if key not in self._settings:
      raise KovaParamsValidationError(f"{key} is kept by its owner, not here")
    if setting.get("applyTiming") == "reboot" and value not in setting.get("immediateValues", ()):
      raise KovaParamsApplyPolicyError(f"{key} takes effect after a reboot; reserve it")

    def change(state, pending):
      state["values"][key] = value
      pending.pop(key, None)
    return self._write(expected_revision, change)

  def reserve(self, key: str, value: Any, expected_revision: int, *, current: Any = None) -> dict[str, Any]:
    """A reboot value: reserved for the next boot; the value in effect now (current for a setting kept elsewhere) is kept, and
    reserving the value already in effect drops the reservation."""
    setting = self._web_setting(key, value)
    if setting.get("applyTiming", "reboot") != "reboot":
      raise KovaParamsApplyPolicyError(f"{key} takes effect at once; save it")

    def change(state, pending):
      now = state["values"][key] if key in self._settings else current
      if value == now:
        pending.pop(key, None)
      else:
        pending[key] = value
    return self._write(expected_revision, change)

  def cancel_reserved(self, key: str, expected_revision: int) -> dict[str, Any]:
    if key not in self._all:
      raise KovaParamsValidationError(f"unknown setting: {key}")
    return self._write(expected_revision, lambda state, pending: pending.pop(key, None))

  def touch(self, expected_revision: int) -> dict[str, Any]:
    """The next revision with nothing else changed (a setting kept elsewhere was saved: open pages read again)."""
    return self._write(expected_revision, lambda state, pending: None)

  def save_elsewhere(self, expected_revision: int, apply, undo, after=None) -> dict[str, Any]:
    """KOVA kova_kovaweb_1216_fix1 (고침 3): a setting kept outside KovaParams (a stock Params key), saved as one step under the
    store lock - the revision is checked first (a request with an older revision changes nothing, also outside), then apply()
    (the outside change, one that undo() can put back), then the next revision (+1, once). When apply or the revision write
    fails, undo() puts the outside value back and the revision stays. after() (what cannot be put back, such as dropping a
    downloaded update) runs only once the revision is written; its errors are not raised.
    KOVA kova_kovaweb_1216_fix3 ([검토 고침 S4]): apply() and undo() read their outside value back (AutoUpdate.save) and the
    revision reads back (_write) - so after() runs only once both read back; an undo() that does not read back raises
    KovaParamsWriteFailed putBackFailed (the outside value changed, the revision did not).
    KOVA: revision 확인 → 곡일 → revision 올림을 잠금 하나 안에서 — 진 요청은 곡일 0, 실패면 되돌림."""
    with self._lock:
      started = []

      def change(state, pending):
        started.append(True)
        apply()
      try:
        result = self._write(expected_revision, change)
      except BaseException as exc:
        if started:
          try:
            undo()
          except Exception as undo_exc:
            raise KovaParamsWriteFailed(f"not saved, and the outside value could not be put back: {undo_exc}", "putBackFailed") from exc
        raise
      if after is not None:
        with contextlib.suppress(Exception):
          after()
      return result

  def update(self, key: str, value: Any, expected_revision: int, *, is_offroad: bool, is_parked: bool = False,
             allowed_risks: frozenset[str] | None = None) -> dict[str, Any]:
    if type(expected_revision) is not int or expected_revision < 0:
      raise KovaParamsValidationError("expected_revision must be a non-negative integer")
    self.check_update(key, value, is_offroad=is_offroad, is_parked=is_parked, allowed_risks=allowed_risks)

    with self._lock:
      state = self._load_state()
      if state["revision"] != expected_revision:
        raise KovaParamsRevisionConflict(f"revision conflict: expected {expected_revision}, current {state['revision']}")
      state["values"][key] = value
      state["revision"] += 1
      self._backend.put(KOVA_PARAMS_KEY, state, block=True)
      return self.document()

  def check_update(self, key: str, value: Any, *, is_offroad: bool, is_parked: bool = False,
                   allowed_risks: frozenset[str] | None = None) -> None:
    """The checks of update() for one value, without saving (kova_settingsfix_1204: the settings import takes the same)."""
    setting = self._settings.get(key)
    if setting is None:
      raise KovaParamsValidationError(f"unknown setting: {key}")
    if setting["access"] != "readWrite" or (allowed_risks is not None and setting.get("risk") not in allowed_risks):
      raise KovaParamsReadOnlyError(f"setting is read-only: {key}")
    if setting.get("savePolicy") == "parked" and not is_parked:
      raise KovaParamsApplyPolicyError(f"setting can only be saved when parked and disengaged: {key}")
    # Offroad settings run from the next start but are saved in Park as well:
    # many installs power the comma down with the ignition.
    if setting.get("savePolicy") != "anytime" and setting["applyPolicy"] in ("offroad", "parked") and not (is_offroad or is_parked):
      raise KovaParamsApplyPolicyError(f"setting can only be changed when parked or offroad: {key}")
    _validate_value(setting, value)

  def update_many(self, changes: dict[str, Any], expected_revision: int, *, is_offroad: bool, is_parked: bool = False,
                  allowed_risks: frozenset[str] | None = None) -> dict[str, Any]:
    """Several values at once (kova_settingsfix_1204, the settings import): every value checked as update() checks it,
    then one write and one revision; nothing is written when any check fails."""
    if type(expected_revision) is not int or expected_revision < 0:
      raise KovaParamsValidationError("expected_revision must be a non-negative integer")
    if not isinstance(changes, dict) or not changes:
      raise KovaParamsValidationError("changes must be a non-empty object")
    for key, value in changes.items():
      self.check_update(key, value, is_offroad=is_offroad, is_parked=is_parked, allowed_risks=allowed_risks)
    with self._lock:
      state = self._load_state()
      if state["revision"] != expected_revision:
        raise KovaParamsRevisionConflict(f"revision conflict: expected {expected_revision}, current {state['revision']}")
      state["values"].update(changes)
      state["revision"] += 1
      self._backend.put(KOVA_PARAMS_KEY, state, block=True)
      return self.document()
