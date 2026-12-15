"""The model selection state file (PLAN 6장 4, API_DRAFT 6장).

KOVA kova_modelsel_impl_1202 (janpoo6427 2026-12-02 18:41):
  <root>/state.json     job · next · previous · apply · the model applied now; written whole (temp file + rename)
  <root>/requests.json  the answer to every write requestId (24 hours, at most 200), so a repeated request gets it again
  <root>/state.lock     one writer at a time (flock), shared by the Gateway threads
Nothing here changes the selected model by itself: after a restart the applied model stays until the driver chooses
another (janpoo 18:41). A broken state.json is set aside and rebuilt from active.json (what modeld loads).
KOVA: 상태 파일. 통째로 원자적 쓰기, requestId 답 24시간 보관. 깨지면 active.json 기준으로 다시 만듦.
"""
from __future__ import annotations

import contextlib
import copy
import fcntl
import hashlib
import json
import os
import random
import threading
import time
from pathlib import Path
from typing import Any

from openpilot.kovapilot.models import model_library as library

STATE_FILE = "state.json"
REQUESTS_FILE = "requests.json"
LOCK_FILE = "state.lock"
STATE_VERSION = 1
REQUEST_KEEP_MS = 24 * 3600 * 1000
REQUEST_KEEP_COUNT = 200
JOBS_KEPT = 20
TRIAL_HISTORY_KEPT = 5
MAX_FILE_BYTES = 4 * 1024 * 1024

APPLY_STATES = ("none", "pending", "loading", "trial", "applied", "failed", "reverting", "reverted", "revert_failed")


def empty_apply() -> dict[str, Any]:
  return {"state": "none", "verdict": "none", "modelId": None, "expectedSourceSha256": None, "loadedSha256": None,
          "loadedAt": None, "reason": None, "trial": None, "failure": None}


def default_state(active: dict | None) -> dict[str, Any]:
  model = {"modelId": active["modelId"], "sha256": active["sha256"]} if active else None
  return {
    "version": STATE_VERSION,
    "revision": 0,
    "fingerprint": None,
    # what active.json points at (None = the bundled model), the model the driver chose and that stays applied
    "active": model,
    # the last model confirmed applied, the one a failed switch goes back to (None = the bundled model)
    "confirmed": copy.deepcopy(model),
    "previous": None,
    "next": None,
    "apply": empty_apply(),
    "work": {},
    "job": None,
    "jobs": [],
    "egpuSeen": False,
    # sha256s that failed a first-drive check on this comma; kept as history only, they can be chosen again
    # (janpoo 2026-12-02 20:00 1=B) and are checked again from the start
    "trialFailed": [],
    # sha256 -> {count: all failed first-drive checks, items: the last TRIAL_HISTORY_KEPT (when, why, how many
    # percent), oldest first}
    "trialHistory": {},
  }


def _valid_state(document) -> bool:
  if not isinstance(document, dict) or document.get("version") != STATE_VERSION:
    return False
  if type(document.get("revision")) is not int or document["revision"] < 0:
    return False
  for key in ("active", "confirmed", "previous"):
    model = document.get(key)
    if model is not None and (not isinstance(model, dict) or not library.is_sha256(model.get("sha256"))):
      return False
  apply = document.get("apply")
  if not isinstance(apply, dict) or apply.get("state") not in APPLY_STATES:
    return False
  if document.get("next") is not None and not isinstance(document["next"], dict):
    return False
  if document.get("job") is not None and not isinstance(document["job"], dict):
    return False
  return (isinstance(document.get("jobs"), list) and isinstance(document.get("work"), dict)
          and type(document.get("egpuSeen")) is bool and isinstance(document.get("trialFailed"), list))


def request_digest(path: str, body: dict) -> str:
  """'Same content' = the path and the whole body (expectedRevision too) as sorted JSON (API_DRAFT 6-2)."""
  return hashlib.sha256(json.dumps({"path": path, "body": body}, sort_keys=True, separators=(",", ":")).encode()).hexdigest()


class StateStore:
  def __init__(self, root: Path, *, clock=None, log=None):
    self.root = Path(root)
    self.clock = clock
    self.log = log
    self._thread_lock = threading.RLock()
    self.recovered = False

  # --- locking --------------------------------------------------------------------------------------------------
  @contextlib.contextmanager
  def locked(self):
    """(state, requests) under the lock; written back (atomically) when changed."""
    with self._thread_lock:
      self.root.mkdir(parents=True, exist_ok=True)
      with open(self.root / LOCK_FILE, "a+b") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        try:
          state = self._load_state()
          requests = self._load_requests()
          before = (json.dumps(state, sort_keys=True), json.dumps(requests, sort_keys=True))
          yield state, requests
          if json.dumps(state, sort_keys=True) != before[0]:
            library.atomic_write_json(self.root / STATE_FILE, state)
          if json.dumps(requests, sort_keys=True) != before[1]:
            library.atomic_write_json(self.root / REQUESTS_FILE, requests)
        finally:
          fcntl.flock(lock, fcntl.LOCK_UN)

  def read(self) -> dict[str, Any]:
    with self.locked() as (state, _):
      return copy.deepcopy(state)

  # --- loading and recovery -----------------------------------------------------------------------------------------
  def _load_state(self) -> dict[str, Any]:
    path = self.root / STATE_FILE
    exists = path.exists()
    document = library.read_small_json(path, MAX_FILE_BYTES) if exists else None
    if exists and not _valid_state(document):
      # keep the broken file for a look later, start again from what modeld loads
      self._log("model selection state broken, rebuilt from active.json")
      try:
        os.replace(path, path.with_name(f"{STATE_FILE}.broken"))
      except OSError:
        pass
      self.recovered = True
      state = default_state(library.read_active(self.root))
      # an app holding the old revision must not match the new state by chance
      state["revision"] = random.randint(1_000_000, 2 ** 31 - 1)
      library.atomic_write_json(path, state)
      return state
    if document is None:
      return default_state(library.read_active(self.root))
    if not isinstance(document.get("trialHistory"), dict):
      # a state file from before the failure history (fd4615f7d): no history, the trialFailed list stays
      document["trialHistory"] = {}
    return document

  def _load_requests(self) -> dict[str, Any]:
    document = library.read_small_json(self.root / REQUESTS_FILE, MAX_FILE_BYTES) if (self.root / REQUESTS_FILE).exists() else None
    if (not isinstance(document, dict) or document.get("version") != 1 or not isinstance(document.get("entries"), list)):
      return {"version": 1, "entries": []}
    return document

  def _log(self, message: str) -> None:
    try:
      if self.log is not None:
        self.log(message)
      else:
        from openpilot.common.swaglog import cloudlog
        cloudlog.warning(message)
    except Exception:
      pass


# --- revision (API_DRAFT 6-1) --------------------------------------------------------------------------------------
def bump_revision(state: dict, projection: Any) -> bool:
  """Raise the revision when what the buttons mean changed (projection = the fields of 6-1). True when raised."""
  fingerprint = hashlib.sha256(json.dumps(projection, sort_keys=True, separators=(",", ":")).encode()).hexdigest()
  if state.get("fingerprint") == fingerprint:
    return False
  first = state.get("fingerprint") is None
  state["fingerprint"] = fingerprint
  if not first:
    state["revision"] += 1
  return not first


# --- requestId (API_DRAFT 6-2) -------------------------------------------------------------------------------------
def _expired(entry: dict, stamp: dict) -> bool:
  at = entry.get("at") or {}
  if at.get("bootId") == stamp["bootId"] and type(at.get("monotonicMs")) is int:
    return stamp["monotonicMs"] - at["monotonicMs"] > REQUEST_KEEP_MS
  if type(at.get("unixMs")) is int and stamp["unixMs"] is not None:
    return stamp["unixMs"] - at["unixMs"] > REQUEST_KEEP_MS
  return False


def find_request(requests: dict, request_id: str, digest: str, stamp: dict) -> tuple[str, dict | None]:
  """('new', None) | ('same', stored answer) | ('reused', None)."""
  requests["entries"] = [e for e in requests["entries"] if isinstance(e, dict) and not _expired(e, stamp)]
  for entry in requests["entries"]:
    if entry.get("requestId") == request_id:
      if entry.get("digest") == digest:
        return "same", {"status": entry["status"], "body": entry["body"]}
      return "reused", None
  return "new", None


def add_trial_failure(state: dict, sha: str, failure: dict) -> None:
  """Keep a failed first-drive check of sha256 in the history (at most TRIAL_HISTORY_KEPT per model)."""
  history = state.setdefault("trialHistory", {})
  entry = history.get(sha)
  if not isinstance(entry, dict) or not isinstance(entry.get("items"), list) or type(entry.get("count")) is not int:
    entry = {"count": 0, "items": []}
  entry["items"] = (entry["items"] + [copy.deepcopy(failure)])[-TRIAL_HISTORY_KEPT:]
  entry["count"] += 1
  history[sha] = entry
  if sha not in state["trialFailed"]:
    state["trialFailed"].append(sha)


def save_request(requests: dict, request_id: str, digest: str, status: int, body: dict, stamp: dict) -> None:
  requests["entries"].append({"requestId": request_id, "digest": digest, "status": status, "body": body, "at": stamp})
  requests["entries"] = requests["entries"][-REQUEST_KEEP_COUNT:]


def now_stamp(clock) -> dict:
  if clock is not None:
    return clock.stamp()
  return {"unixMs": int(time.time() * 1000), "unixSynced": False, "monotonicMs": time.monotonic_ns() // 1_000_000,  # noqa: TID251
          "bootId": "unknown"}
