"""Time stamps of the model selection API (API_DRAFT 8장 나).

KOVA kova_modelsel_impl_1202 (janpoo6427 2026-12-02 18:41): every time field is
{"unixMs", "unixSynced", "monotonicMs", "bootId"}. unixMs is null when the date fails the date check
(common/time_helpers.system_time_valid); unixSynced is true only when a sync was confirmed. Stdlib only.
KOVA: 시각 묶음. 날짜가 말이 안 되면 unixMs null, 동기화가 확인된 때만 unixSynced true(추정으로 true 안 만듦).
"""
from __future__ import annotations

import datetime
import time
from collections.abc import Callable
from pathlib import Path

BOOT_ID_PATH = Path("/proc/sys/kernel/random/boot_id")
# systemd-timesyncd creates this file once the clock was synchronized from the network (not measured on the comma yet)
TIMESYNC_FLAG = Path("/run/systemd/timesync/synchronized")
MIN_DATE = datetime.datetime(year=2025, month=2, day=21)
MAX_DATE = datetime.datetime(year=2035, month=1, day=1)


def read_boot_id(path: Path = BOOT_ID_PATH) -> str:
  try:
    value = path.read_text().strip()
  except OSError:
    return "unknown"
  return value or "unknown"


def date_valid(now: float | None = None) -> bool:
  """The same check as common/time_helpers.system_time_valid (stdlib copy so this file has no openpilot import)."""
  try:
    from openpilot.common.time_helpers import system_time_valid
    if now is None:
      return bool(system_time_valid())
  except Exception:
    pass
  current = datetime.datetime.fromtimestamp(time.time() if now is None else now)  # noqa: TID251 (the date check needs the wall clock)
  return MIN_DATE < current < MAX_DATE


def sync_source(flag: Path = TIMESYNC_FLAG) -> str | None:
  try:
    return "network" if flag.exists() else None
  except OSError:
    return None


class Clock:
  """Reads the clocks once per call; every part can be replaced in tests."""

  def __init__(self, *, wall: Callable[[], float] = time.time, monotonic_ns: Callable[[], int] = time.monotonic_ns,  # noqa: TID251
               boot_id: Callable[[], str] = read_boot_id, valid: Callable[[float], bool] | None = None,
               synced: Callable[[], str | None] = sync_source):
    self.wall = wall
    self.monotonic_ns = monotonic_ns
    self.boot_id = boot_id
    self.valid = valid if valid is not None else (lambda now: date_valid(now if wall is not time.time else None))  # noqa: TID251
    self.synced = synced

  def stamp(self) -> dict:
    now = self.wall()
    valid = bool(self.valid(now))
    source = self.synced() if valid else None
    return {"unixMs": int(now * 1000) if valid else None, "unixSynced": bool(valid and source is not None),
            "monotonicMs": int(self.monotonic_ns() // 1_000_000), "bootId": self.boot_id()}

  def clock(self) -> dict:
    stamp = self.stamp()
    source = self.synced() if stamp["unixMs"] is not None else None
    return {"dateValid": stamp["unixMs"] is not None, "synced": stamp["unixSynced"], "syncSource": source if stamp["unixSynced"] else None,
            "bootId": stamp["bootId"], "monotonicMs": stamp["monotonicMs"], "unixMs": stamp["unixMs"]}


def is_stamp(value) -> bool:
  return (isinstance(value, dict) and set(value) == {"unixMs", "unixSynced", "monotonicMs", "bootId"}
          and (value["unixMs"] is None or type(value["unixMs"]) is int) and type(value["unixSynced"]) is bool
          and type(value["monotonicMs"]) is int and isinstance(value["bootId"], str))
