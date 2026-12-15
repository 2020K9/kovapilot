import json
import os
from pathlib import Path
from tempfile import NamedTemporaryFile

from openpilot.kovapilot.config.kova_params import (CRUISE_SYNC_KEY, CRUISE_SYNC_SHADOW_KEY, LABS_ENABLED_KEY, KovaParamsError,
                                                   KovaParamsStore, bundled_setting)
from openpilot.kovapilot.config.setting_conditions import setting_effective


def read_cruise_sync_settings(store: KovaParamsStore) -> tuple[bool, bool]:
  try:
    values = store.values()
  except (KovaParamsError, RuntimeError):
    return False, False
  # KOVA kova_paramstree_1208 (janpoo 12/08 12:48:24 decision 6 'a labs option, its settings under it, not shown while it is off'):
  # the diagnostics is under the labs switch; with it off it is hidden and off on the car (the same judgement, setting_conditions;
  # the saved value stays). With it on as before (its car conditions are card's own: it only logs in stock ACC).
  # KOVA: 실험실이 꺼져 있으면 진단은 숨고 차에서도 꺼짐(같은 조건 판단, 저장값 그대로). 실험실 켬이면 지금과 같음.
  stock_shadow = setting_effective(bundled_setting(CRUISE_SYNC_SHADOW_KEY), values)
  return values[CRUISE_SYNC_KEY] == 1, stock_shadow == 1


def read_labs_enabled(store) -> int:
  """KOVA kova_paramstree_1208: labs.enabled (LABS_ENABLED_KEY) as the car takes it, 0 when unreadable; the settings under it
  take it through their dependency (read_cruise_sync_settings)."""
  try:
    value = store.values().get(LABS_ENABLED_KEY, 0)
  except (KovaParamsError, RuntimeError):
    return 0
  return value if type(value) is int and value in (0, 1) else 0


def _applied_path() -> Path:
  from openpilot.common.hardware.hw import Paths
  return Path(Paths.shm_path()) / f"kova-card-cruise-sync{os.getenv('OPENPILOT_PREFIX', '')}.json"


def publish_applied_cruise_sync(enabled: bool) -> None:
  publish_applied_setting(_applied_path(), int(enabled))


def publish_applied_setting(path: Path, value: int | str) -> None:
  with NamedTemporaryFile(mode="w", encoding="utf-8", dir=path.parent, delete=False) as stream:
    temporary = Path(stream.name)
    try:
      json.dump({"pid": os.getpid(), "value": value}, stream)
      stream.flush()
      temporary.replace(path)
    finally:
      temporary.unlink(missing_ok=True)


def applied_cruise_sync(card_pid: int | None) -> int | None:
  value = read_applied_setting(_applied_path(), card_pid)
  return value if type(value) is int and value in (0, 1) else None


def read_applied_setting(path: Path, process_pid: int | None) -> int | str | None:
  if process_pid is None or process_pid <= 0:
    return None
  try:
    data = json.loads(path.read_text(encoding="utf-8"))
  except (OSError, ValueError):
    return None
  if isinstance(data, dict) and data.get("pid") == process_pid and type(data.get("value")) in (int, str):
    return data["value"]
  return None
