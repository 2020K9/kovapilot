"""KOVA kova_cpu50_1202: settings that are read many times a second without the repeated work.

card reads the settings every 0.1 s (params_thread) and selfdrived the automatic cruise every second. Each read made a new
KovaParamsStore, which loads and checks the bundled catalog (kova_params.json) twice, and then decoded and checked the saved
KovaParams (worker 12/02: 0.73 ms of the 0.1 s card thread, 90 % of it the catalog). Here the store is made once and made
again only when kova_params.json changed (inode, modification time or size), and the saved values are decoded again only
when the bytes of the saved KovaParams file changed. values() returns what KovaParamsStore(ParamsKovaParamsBackend(params))
.values() returns: the same catalog and the same saved bytes give the same values, and errors are raised the same way.
"""
import os
from pathlib import Path
from threading import Lock
from typing import Any

from openpilot.kovapilot.config.kova_params import CATALOG_PATH, KOVA_PARAMS_KEY, KovaParamsStore, ParamsKovaParamsBackend


def _catalog_stamp() -> tuple[int, int, int] | None:
  try:
    st = os.stat(CATALOG_PATH)
  except OSError:
    return None
  return st.st_ino, st.st_mtime_ns, st.st_size


def saved_stamp(params: Any) -> tuple[int, int, int] | None:
  """(inode, mtime, size) of the saved KovaParams file, None when unknown: a process that reads a setting again while
  driving looks at this first and reads only when it changed (kova_settingsapply_1203 B)."""
  get_path = getattr(params, "get_param_path", None)
  if get_path is None:
    return None
  try:
    st = os.stat(get_path(KOVA_PARAMS_KEY))
  except (OSError, TypeError, ValueError):
    return None
  return st.st_ino, st.st_mtime_ns, st.st_size


def file_stamp(path: Any) -> tuple[int, int, int] | None:
  """(inode, mtime, size) of a file, None when it cannot be seen (kova_settingsapply2_1203)."""
  try:
    st = os.stat(path)
  except (OSError, TypeError, ValueError):
    return None
  return st.st_ino, st.st_mtime_ns, st.st_size


def param_stamp(params: Any, key: str) -> tuple[int, int, int] | None:
  """(inode, mtime, size) of one Params file, None when unknown. card writes CarParams once at every start (cleared at the
  onroad transition), so its stamp tells one start from another (kova_settingsapply2_1203: plannerd and navcamd)."""
  get_path = getattr(params, "get_param_path", None)
  if get_path is None:
    return None
  try:
    path = get_path(key)
  except (OSError, RuntimeError, TypeError, ValueError):
    return None
  return file_stamp(path)


class CachedKovaValues:
  def __init__(self, params: Any) -> None:
    self._params = params
    self._lock = Lock()
    self._catalog = _catalog_stamp()
    self._store = KovaParamsStore(ParamsKovaParamsBackend(params))
    self._values: dict[str, Any] | None = None
    self._raw: bytes | None = None

  def _saved_bytes(self) -> bytes | None:
    """The saved KovaParams file as it is on disk, None when it cannot be read (then values() decodes every call)."""
    get_path = getattr(self._params, "get_param_path", None)
    if get_path is None:
      return None
    try:
      return Path(get_path(KOVA_PARAMS_KEY)).read_bytes()
    except (OSError, TypeError, ValueError):
      return None

  def values(self) -> dict[str, Any]:
    with self._lock:
      catalog = _catalog_stamp()
      if catalog is None or catalog != self._catalog:
        self._store = KovaParamsStore(ParamsKovaParamsBackend(self._params))
        self._catalog = catalog
        self._values = None
      raw = self._saved_bytes()
      if self._values is None or raw is None or raw != self._raw:
        values = self._store.values()
        self._values, self._raw = values, raw
      return dict(self._values)


class OnceValues:
  """KOVA kova_cpuopt4_1207 (janpoo 12/07 10:17:31): one values() of a store (CachedKovaValues) for the readers of one pass
  (card's params_thread asks three settings every 0.1 s, and each asked read the KovaParams file again). Each reader gets
  those values (a new dict) or the same error, as from its own read at that moment.
  KOVA: 한 바퀴에 설정 파일을 한 번만 읽어 세 읽기가 같이 씀(못 읽으면 셋 다 같은 오류)."""

  def __init__(self, store: Any) -> None:
    try:
      self._values, self._error = store.values(), None
    except Exception as error:  # each reader handles it as before
      self._values, self._error = None, error

  def values(self) -> dict[str, Any]:
    if self._error is not None:
      raise self._error
    return dict(self._values)


_shared_lock = Lock()
_shared: tuple[Any, CachedKovaValues] | None = None


def cached_values(params: Any) -> CachedKovaValues:
  """One CachedKovaValues per process for the last Params object asked for (read_auto_cruise)."""
  global _shared
  with _shared_lock:
    if _shared is None or _shared[0] is not params:
      _shared = (params, CachedKovaValues(params))
    return _shared[1]


def kova_values(params: Any) -> dict[str, Any]:
  """KOVA kova_setlite_1207 (janpoo 12/07 07:05:21 'C'): what KovaParamsStore(ParamsKovaParamsBackend(params)).values()
  returns, through the one CachedKovaValues of this Params (cached_values). modeld reads six settings every second (the
  readers of lane_centering, auto_lane_change, lane_camera (removed by kova_frontcell_1209) and nav_blinker, all with modeld's one Params) and each read made
  a new store, which loads and checks the catalog twice (on the comma that frame took 36.7 ms besides the model, 12/07
  06:20:02). Now the catalog is loaded once (again when kova_params.json changed) and the saved values are decoded only
  when their bytes changed, so a saved change applies at the next read as before. params None (a new Params() at every
  read) is read the old way."""
  # KOVA: 1초마다 여섯 번 읽던 것을 이 Params 의 캐시 하나로 — 값·잘못·기본값은 앞과 같음, 저장 값이 바뀌면 다음 읽기에 적용
  if params is None:
    return KovaParamsStore(ParamsKovaParamsBackend(params)).values()
  return cached_values(params).values()
