"""Which driving model modeld loaded and runs, for the KovaLink vehicle info (gateway/vehicle_info.py).

KOVA kova_vehinfo_1201 (janpoo6427 2026-12-01 09:24): modeld only records what it did; the model inputs,
outputs, timing and control stay as they were. Every failure here is logged and ignored.
KOVA: modeld가 무엇을 불러와 돌리는지 기록만 함(모델 계산·출력·제어는 그대로, 실패해도 modeld는 안 죽음).

Record (param KovaModelProvenance, cleared on manager start):
  {"version": 1, "generation": <new per modeld start>, "pid": <modeld pid>, "pidStartTime": </proc/<pid>/stat starttime>,
   "running": "big" | "local" | null, "runningSince": <time.monotonic_ns()> | null,
   "local": {"file", "sha256", "sha256Full", "sourceSha256", "state", "loadedAt"}, "big": {... the same}}
sha256 is the first 12 hex characters of the file modeld loaded, hashed in a low-priority thread after the loads;
it stays null when the file changed (inode, size or mtime) between the load and the hash.
KOVA kova_modelname_1202: sha256Full is the whole sha256 of that same hash (for the model name, vehicle/model_names.py).
sourceSha256 (local only) is the sha256 of the onnx that pkl was built from, from the build record next to it, only when
that record names exactly this sha256Full; else null. Hashed once per load: the Gateway never hashes model files.
KOVA kova_modelsel_impl_1202: big may also hold selectedSha256 (the chosen downloaded model this modeld uses, absent for
the bundled one) and failure (why the big model did not load: load_failed, load_timeout, sha_mismatch, egpu_absent).
"""
from __future__ import annotations

import hashlib
import os
import threading
import time
import uuid
from pathlib import Path

from openpilot.kovapilot.vehicle.model_names import read_build_source

PARAM = "KovaModelProvenance"
RECORD_VERSION = 1
SHA_PREFIX_LENGTH = 12
LOCAL, BIG = "local", "big"
SLOTS = (LOCAL, BIG)
LOCAL_STATES = ("running", "loaded", "not_loaded")
BIG_STATES = ("running", "loading", "failed", "not_detected", "not_built", "not_loaded")
STATES = {LOCAL: LOCAL_STATES, BIG: BIG_STATES}
_HASH_CHUNK = 1 << 20
_NO_HASH = {"sha256": None, "sha256Full": None, "sourceSha256": None}


def process_start_time(pid: int) -> int | None:
  """starttime (field 22 of /proc/<pid>/stat, clock ticks since boot) of a live, non-zombie process."""
  try:
    stat = Path(f"/proc/{int(pid)}/stat").read_text()
    # the command name (field 2) can hold spaces and parentheses
    fields = stat[stat.rindex(")") + 2:].split()
    if fields[0] in ("Z", "X", "x"):
      return None
    return int(fields[19])
  except (OSError, ValueError, IndexError, TypeError):
    return None


def _identity(path: Path) -> tuple[int, int, int, int] | None:
  try:
    st = os.stat(path)
  except OSError:
    return None
  return st.st_dev, st.st_ino, st.st_size, st.st_mtime_ns


def file_sha256_prefix(path: Path, identity: tuple[int, int, int, int] | None) -> str | None:
  """sha256 prefix of path, or None when it cannot be read or is no longer the file seen before the load."""
  sha = file_sha256(path, identity)
  return None if sha is None else sha[:SHA_PREFIX_LENGTH]


def file_sha256(path: Path, identity: tuple[int, int, int, int] | None) -> str | None:
  """Whole sha256 of path, or None when it cannot be read or is no longer the file seen before the load."""
  if identity is None or _identity(path) != identity:
    return None
  digest = hashlib.sha256()
  buffer = bytearray(_HASH_CHUNK)
  view = memoryview(buffer)
  try:
    with open(path, "rb") as stream:
      while count := stream.readinto(buffer):
        digest.update(view[:count])
  except OSError:
    return None
  if _identity(path) != identity:
    return None
  return digest.hexdigest()


def _lower_thread_priority() -> None:
  try:
    os.setpriority(os.PRIO_PROCESS, threading.get_native_id(), 19)
  except (OSError, AttributeError):
    pass


class ModelProvenance:
  """Collects what modeld loaded and writes the whole record after each change. Never raises."""

  def __init__(self, params, *, pid: int | None = None, clock=time.monotonic_ns, hasher=file_sha256,
               start_hash=None, hash_in_thread: bool = True, start_time=process_start_time, log=None,
               build_source=read_build_source):
    self.params = params
    self.clock = clock
    self.hasher = hasher
    self.build_source = build_source
    if start_hash is None:
      start_hash = self._hash_in_thread if hash_in_thread else self._hash_now
    self.start_hash = start_hash
    self.log = log
    self.lock = threading.Lock()
    self.write_failed = False
    try:
      self.pid = os.getpid() if pid is None else pid
      self.pid_start_time = start_time(self.pid)
    except Exception:
      self.pid, self.pid_start_time = None, None
    self.generation = uuid.uuid4().hex
    self.running: str | None = None
    self.running_since: int | None = None
    self.models = {slot: {"file": None, "sha256": None, "sha256Full": None, "sourceSha256": None, "state": "not_loaded",
                          "loadedAt": None} for slot in SLOTS}
    self._identities: dict[str, tuple | None] = {}
    self._pending: list[tuple[str, Path, tuple | None]] = []

  # --- modeld events ---------------------------------------------------------------------------------------
  def select(self, sha256: str | None) -> None:
    """The chosen big model (kovapilot/models active.json) this modeld uses; nothing for the bundled one."""
    if sha256 is None:
      return
    self._event(self.models[BIG].__setitem__, "selectedSha256", sha256)

  def big_unavailable(self, state: str) -> None:
    """The big model is not built here or no chestnut was found: it is not loaded."""
    self._event(self._set_state, BIG, state if state in ("not_built", "not_detected") else "not_loaded")

  def begin_load(self, slot: str, path) -> None:
    """Called before the file is opened: remember which file it was."""
    def change():
      model = self.models[slot]
      model.update(file=Path(path).name, loadedAt=None, **_NO_HASH)
      self._identities[slot] = _identity(Path(path))
      if slot == BIG:
        model["state"] = "loading"
    self._event(change)

  def loaded(self, slot: str, path) -> None:
    """The model in path finished loading (and warming up)."""
    def change():
      model = self.models[slot]
      model.update(file=Path(path).name, loadedAt=self.clock(), **_NO_HASH)
      if model["state"] != "running":
        model["state"] = "loaded"
      return self._identities.get(slot)
    identity = self._event(change)
    # hashed later (start_hashes), so the hash never slows the loads
    self._pending.append((slot, Path(path), identity))

  def start_hashes(self) -> None:
    """Start hashing the loaded files. modeld calls this once after the loads, before it becomes realtime,
    so the hash threads keep normal scheduling."""
    pending, self._pending = self._pending, []
    for slot, path, identity in pending:
      try:
        self.start_hash(slot, path, identity)
      except Exception:
        self._log_exception("model provenance hash start failed")

  def failed(self, slot: str, reason: str | None = None) -> None:
    """The big model did not load (reason) or stopped running (no reason)."""
    def change():
      model = self.models[slot]
      model.update(loadedAt=None, state="failed" if slot == BIG else "not_loaded", **_NO_HASH)
      if reason is not None and slot == BIG:
        model["failure"] = reason
      else:
        model.pop("failure", None)
      if self.running == slot:
        self.running, self.running_since = None, None
    self._event(change)

  def run(self, slot: str) -> None:
    """modeld publishes modelV2 from this model from now on."""
    def change():
      for other in SLOTS:
        if other != slot and self.models[other]["state"] == "running":
          self.models[other]["state"] = "loaded"
      self.models[slot]["state"] = "running"
      self.running, self.running_since = slot, self.clock()
    self._event(change)

  def record(self) -> dict:
    with self.lock:
      return self._record()

  # --- internals -------------------------------------------------------------------------------------------
  def _record(self) -> dict:
    return {"version": RECORD_VERSION, "generation": self.generation, "pid": self.pid, "pidStartTime": self.pid_start_time,
            "running": self.running, "runningSince": self.running_since,
            "local": dict(self.models[LOCAL]), "big": dict(self.models[BIG])}

  def _set_state(self, slot: str, state: str) -> None:
    self.models[slot]["state"] = state

  def _event(self, change, *args):
    try:
      with self.lock:
        result = change(*args)
        record = self._record()
      self._write(record)
      return result
    except Exception:
      self._log_exception("model provenance update failed")
      return None

  def _write(self, record: dict) -> None:
    try:
      self.params.put(PARAM, record)
      self.write_failed = False
    except Exception:
      if not self.write_failed:
        self._log_exception("model provenance write failed")
      self.write_failed = True

  def _hash_done(self, slot: str, path: Path, loaded_at: int | None, sha: str | None, source_sha: str | None = None) -> None:
    def change():
      model = self.models[slot]
      # only for the same load: a later load, failure or a different file keeps its own record
      if sha is None or model["loadedAt"] != loaded_at or model["file"] != path.name or model["state"] not in ("running", "loaded"):
        return
      model["sha256"] = sha[:SHA_PREFIX_LENGTH]
      model["sha256Full"] = sha if len(sha) == 64 else None
      model["sourceSha256"] = source_sha if model["sha256Full"] is not None else None
    self._event(change)

  def _hash_now(self, slot: str, path: Path, identity) -> None:
    with self.lock:
      loaded_at = self.models[slot]["loadedAt"]
    try:
      sha = self.hasher(path, identity)
    except Exception:
      sha = None
    source_sha = None
    if slot == LOCAL and sha is not None:
      # the onnx this pkl was built from (build record next to it, written by the build)
      try:
        source_sha = self.build_source(path, sha)
      except Exception:
        source_sha = None
    self._hash_done(slot, path, loaded_at, sha, source_sha)

  def _hash_in_thread(self, slot: str, path: Path, identity) -> None:
    def work():
      _lower_thread_priority()
      self._hash_now(slot, path, identity)

    threading.Thread(target=work, name=f"kova-model-sha-{slot}", daemon=True).start()

  def _log_exception(self, message: str) -> None:
    try:
      if self.log is None:
        from openpilot.common.swaglog import cloudlog
        cloudlog.exception(message)
      else:
        self.log(message)
    except Exception:
      pass
