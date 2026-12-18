"""Model selection service in the KovaLink Gateway: GET /v1/models document, the four writes, the download and the
once-a-second judge (API_DRAFT 판3, PLAN 6장).

KOVA kova_modelsel_impl_1202 (janpoo6427 2026-12-02 18:41). Everything the app sees comes from the state file and
what modeld recorded, so a Gateway or device restart or an app reconnect shows the same models; nothing here picks
a model by itself (the applied model stays until the driver chooses another).
KOVA: 모델 고르기 서비스(문서·조작·받기·판정). 상태는 파일에, 재시작·재접속 뒤에도 같음. 스스로 모델을 고르지 않음.
"""
from __future__ import annotations

import collections
import copy
import threading
import time
import uuid
from collections.abc import Callable
from pathlib import Path
from typing import Any

from openpilot.kovapilot.models import model_apply, model_download, model_library as library
from openpilot.kovapilot.models.catalog import Catalog, load_catalog
from openpilot.kovapilot.models.model_apply import Frames, Judge, Observation
from openpilot.kovapilot.models.model_state import JOBS_KEPT, StateStore, bump_revision, find_request, request_digest, save_request
from openpilot.kovapilot.models.timebase import Clock

SCHEMA_VERSION = 1
ACTIVE_PHASES = ("queued", "downloading", "paused", "verifying")
CANCELLABLE = ACTIVE_PHASES
AUTO_RETRIES = 3
RETRY_DELAYS = (5.0, 15.0, 45.0)
PROGRESS_WRITE_S = 1.0
WRITE_PATHS = ("/v1/models/request", "/v1/models/cancel", "/v1/models/retry", "/v1/models/unschedule")
REQUEST_FIELDS = {"/v1/models/request": ({"requestId", "modelId", "sha256", "expectedRevision", "schedule"}, {"allowMetered"}),
                  "/v1/models/cancel": ({"requestId", "jobId", "expectedRevision"}, set()),
                  "/v1/models/retry": ({"requestId", "jobId", "expectedRevision"}, set()),
                  "/v1/models/unschedule": ({"requestId", "expectedRevision"}, set())}
ERROR_MESSAGES = {"invalid_request": "요청 모양이 틀렸습니다", "not_authorized": "주인만 바꿀 수 있습니다",
                  "unknown_model": "목록에 없는 모델입니다", "unknown_job": "모르는 받기 작업입니다",
                  "models_changed": "상태가 바뀌었습니다. 다시 읽어 주세요", "request_id_reused": "같은 요청 번호에 다른 내용입니다",
                  "job_running": "다른 모델을 받는 중입니다", "not_selectable": "고를 수 없는 모델입니다",
                  "job_not_cancellable": "멈출 받기가 아닙니다", "not_retryable": "다시 받을 수 없습니다. 처음부터 받아 주세요",
                  "revert_not_cancellable": "이전 모델로 돌아가는 예약은 취소할 수 없습니다",
                  "already_applied": "이미 이번 시동에 올라갔습니다", "nothing_scheduled": "예약이 없습니다",
                  "insufficient_space": "공간이 모자랍니다", "models_unavailable": "모델 상태를 읽지 못했습니다"}
RETRYABLE_ERRORS = {"models_changed", "job_running", "models_unavailable"}
TRIAL_WARNING = "이 기기에서 첫 주행 검사에 실패했던 모델입니다. 다시 고르면 검사를 처음부터 다시 받고, 또 실패하면 이전 모델로 돌아갑니다."


def error_body(code: str, **extra) -> dict:
  return {"error": {"code": code, "message": ERROR_MESSAGES[code], "retryable": code in RETRYABLE_ERRORS, **extra}}


def _public(value):
  """A copy without the internal keys (they start with '_')."""
  if isinstance(value, dict):
    return {k: _public(v) for k, v in value.items() if not k.startswith("_")}
  if isinstance(value, list):
    return [_public(v) for v in value]
  return value


class FrameCounter:
  """Counts the big model modelV2 frames between two ticks: dropped camera frames (frameId gaps, like modeld) and model
  runs over 50 ms. The first 10 frames after a gap are the warm-up and not counted (modeld does the same)."""

  WARMUP = 10

  def __init__(self):
    self.lock = threading.Lock()
    self.pending = Frames()
    self.last: tuple[int, bool] | None = None
    self._prev_id: int | None = None
    self._prev_time: int | None = None
    self._warm = 0

  def add(self, log_mono_time: int, big: bool, frame_id: int, execution_s: float) -> None:
    with self.lock:
      self.last = (int(log_mono_time), bool(big))
      if not big:
        self._prev_id, self._warm = None, 0
        return
      restart = (self._prev_id is None or frame_id <= self._prev_id or frame_id - self._prev_id > 100
                 or self._prev_time is None or log_mono_time - self._prev_time > 1_000_000_000)
      gap = 0 if restart else frame_id - self._prev_id - 1
      self._prev_id, self._prev_time = frame_id, log_mono_time
      if restart:
        self._warm = 0
      self._warm += 1
      if self._warm <= self.WARMUP:
        return
      self.pending.frames += 1
      self.pending.dropped += min(gap, 10)
      ms = float(execution_s) * 1000.0
      if ms > model_apply.SLOW_MS:
        self.pending.slow += 1
      self.pending.max_ms = max(self.pending.max_ms, ms)

  def take(self) -> Frames:
    with self.lock:
      frames, self.pending = self.pending, Frames()
      return frames


class ModelService:
  def __init__(self, params, *, root: Path | None = None, catalog: Catalog | None = None, clock: Clock | None = None,
               offroad: Callable[[], bool], parked: Callable[[], bool] | None = None,
               device_state: Callable[[], dict | None] = lambda: None, counter: FrameCounter | None = None,
               start_time: Callable[[int], int | None] | None = None, commit: Callable[[], str | None] = lambda: None,
               opener=None, free: Callable[[Path], int] = library.free_bytes, reserve: int = library.RESERVE_BYTES,
               monotonic_ns: Callable[[], int] = time.monotonic_ns, sleep: Callable[[float], None] = time.sleep,
               names=None):
    from openpilot.kovapilot.vehicle.model_provenance import process_start_time
    self.params = params
    self.root = library.default_root() if root is None else Path(root)
    self.catalog = load_catalog() if catalog is None else catalog
    self.clock = Clock() if clock is None else clock
    self.offroad = offroad
    self.parked = parked
    self.device_state = device_state
    self.counter = FrameCounter() if counter is None else counter
    self.start_time = process_start_time if start_time is None else start_time
    self.commit = commit
    self.opener = opener
    self.free = free
    self.reserve = reserve
    self.monotonic_ns = monotonic_ns
    self.sleep = sleep
    self.names = names
    self.store = StateStore(self.root, clock=self.clock)
    builtin = self.catalog.builtin
    self.builtin_sha = builtin["sha256"] if builtin else None
    self.judge = Judge(self.root, self.builtin_sha, {m["sha256"]: m["modelId"] for m in self.catalog.models})
    self._offroad_since: int | None = None
    self._cancel: set[str] = set()
    self._progress: dict[str, Any] = {}
    self._rates: collections.deque = collections.deque()
    self._wake = threading.Event()
    self._stop = threading.Event()
    self._threads: list[threading.Thread] = []
    self._retry_at: float = 0.0
    self.recover()

  # --- start ------------------------------------------------------------------------------------------------------
  def recover(self) -> None:
    """After a Gateway or device restart: a download that was running is 'interrupted' (retryable); nothing else
    changes, so the applied model and any plan stay as they were."""
    with self.store.locked() as (state, _):
      job = state["job"]
      if job is not None and job["phase"] in ("downloading", "verifying"):
        resumable = library.partial_bytes(self.root, job["sha256"]) > 0
        job.update(phase="failed", pause=None, resumable=resumable, bytesPerSecond=0, updatedAt=self.clock.stamp(),
                   error={"code": "interrupted", "retryable": True, "message": model_download.MESSAGES["interrupted"]})
        job["progressSeq"] += 1

  def start(self) -> None:
    for target, name in ((self._tick_loop, "kova-models-tick"), (self._download_loop, "kova-models-download")):
      thread = threading.Thread(target=target, name=name, daemon=True)
      thread.start()
      self._threads.append(thread)

  def stop(self) -> None:
    self._stop.set()
    self._wake.set()

  # --- observation ------------------------------------------------------------------------------------------------
  def _record(self):
    from openpilot.kovapilot.gateway.vehicle_info import _valid_record
    from openpilot.kovapilot.vehicle.model_provenance import PARAM
    try:
      record = self.params.get(PARAM)
    except Exception:
      return None, False
    if not _valid_record(record):
      return None, False
    try:
      alive = self.start_time(record["pid"]) == record["pidStartTime"]
    except Exception:
      alive = False
    return record, alive

  def observe(self, *, take_frames: bool) -> Observation:
    now = self.monotonic_ns()
    offroad = bool(self.offroad())
    if offroad:
      if self._offroad_since is None:
        self._offroad_since = now
    else:
      self._offroad_since = None
    record, alive = self._record()
    frames = self.counter.take() if take_frames else Frames()
    return Observation(offroad=offroad, offroad_ms=(now - self._offroad_since) // 1_000_000 if offroad else None,
                       record=record, modeld_alive=alive, model_v2=self.counter.last, now_ns=now,
                       stamp=self.clock.stamp(), frames=frames)

  # --- the judge ----------------------------------------------------------------------------------------------------
  def tick(self) -> None:
    obs = self.observe(take_frames=True)
    with self.store.locked() as (state, _):
      self.judge.tick(state, obs)
      if obs.offroad and obs.offroad_ms is not None and obs.offroad_ms >= model_apply.SWAP_OFFROAD_MS and not obs.modeld_alive:
        library.cleanup(self.root, self._protected(state))
      self._finish_revision(state, obs)

  def _protected(self, state: dict) -> set[str]:
    keep = set()
    for model in (state["active"], state["confirmed"], state["previous"], (state["next"] or {}).get("_store"),
                  state["work"].get("revertTo"), state["work"].get("fromActive")):
      if model:
        keep.add(model["sha256"])
    if state["job"] is not None and state["job"]["phase"] not in ("cancelled",):
      keep.add(state["job"]["sha256"])
    return keep

  def _tick_loop(self) -> None:
    while not self._stop.is_set():
      try:
        self.tick()
      except Exception:
        self._log("model selection tick failed")
      self._stop.wait(1.0)

  # --- the document -------------------------------------------------------------------------------------------------
  def _device(self) -> dict:
    try:
      ds = self.device_state()
    except Exception:
      ds = None
    return ds or {}

  def _storage(self, state: dict) -> dict:
    job = state["job"]
    required = 0
    if job is not None and job["phase"] in ACTIVE_PHASES + ("failed",):
      entry = self.catalog.by_sha.get(job["sha256"])
      size = (entry or {}).get("sizeBytes") or 0
      required = max(0, size - library.partial_bytes(self.root, job["sha256"]))
    try:
      free = int(self.free(self.root))
    except OSError:
      free = 0
    return {"freeBytes": free, "reserveBytes": self.reserve, "requiredBytes": required,
            "enough": free - required >= self.reserve, "modelsBytes": library.models_bytes(self.root),
            "maxStoredModels": library.MAX_STORED_MODELS}

  def _stored(self, entry: dict) -> str:
    if entry["source"]["kind"] == "builtin":
      return "builtin"
    if library.is_verified(self.root, entry["sha256"], entry.get("sizeBytes")):
      return "verified"
    if library.partial_bytes(self.root, entry["sha256"]) > 0:
      return "partial"
    return "none"

  def _reasons(self, entry: dict, state: dict, stored: str, free: int, metered: bool | None,
               allow_metered: bool = False) -> list[str]:
    reasons = []
    if not self.catalog.valid:
      return ["catalog_invalid"]
    active_sha = self._shown_sha(state)
    nxt = state["next"]
    if entry["sha256"] == active_sha:
      reasons.append("already_current")
    elif nxt is not None and nxt["sha256"] == entry["sha256"]:
      reasons.append("already_next")
    if entry["retired"]:
      reasons.append("retired")
    if entry["target"] not in ("egpu", "jetson"):
      reasons.append("target_not_supported")
    # KOVA kova_jetlink_1218: Jetson (JetLink) models are the user's own choice (the carrot models are third-party,
    # license unknown); the official-only license gate stays for local eGPU/comma models.
    if entry["license"]["status"] != "known" and entry["target"] != "jetson":
      reasons.append("license_unknown")
    runtime = entry["runtime"]["status"]
    if runtime == "mismatch":
      reasons.append("runtime_mismatch")
    elif runtime == "unverified":
      reasons.append("runtime_unverified")
    if entry["warp"] != "same":
      reasons.append("warp_mismatch")
    if entry["nav"] and entry["target"] != "jetson":
      reasons.append("nav_inputs_unsupported")
    if entry["target"] == "egpu" and not state["egpuSeen"]:
      reasons.append("egpu_not_seen")
    # a model that failed its first-drive check here stays selectable (janpoo 2026-12-02 20:00 1=B): the app shows
    # trialHistory and warning, the new choice is checked again from the start (model_apply.schedule)
    needs_download = stored not in ("builtin", "verified")
    job = state["job"]
    if job is not None and job["phase"] in ACTIVE_PHASES and (needs_download or job["sha256"] == entry["sha256"]):
      reasons.append("job_running")
    if needs_download:
      if entry["source"].get("url") is None and "license_unknown" not in reasons and "runtime_unverified" not in reasons:
        reasons.append("runtime_unverified")
      remaining = (entry.get("sizeBytes") or 0) - library.partial_bytes(self.root, entry["sha256"])
      if free - remaining < self.reserve:
        reasons.append("insufficient_space")
      if metered and not allow_metered:
        reasons.append("metered_network")
    return reasons

  def _shown(self, state: dict) -> dict | None:
    """The model that ran last: between the offroad swap and the next ignition that is still the one before it."""
    return state["work"]["fromActive"] if "fromActive" in state["work"] else state["active"]

  def _shown_sha(self, state: dict) -> str | None:
    shown = self._shown(state)
    return shown["sha256"] if shown else self.builtin_sha

  def _current(self, state: dict, obs: Observation) -> dict:
    from openpilot.kovapilot.gateway.vehicle_info import running_models
    from openpilot.kovapilot.vehicle.model_names import read_build_source
    active = state["active"]
    active_sha = self._shown_sha(state)
    entry = self.catalog.by_sha.get(active_sha) if active_sha else None
    base = {"modelId": entry["modelId"] if entry else None, "displayName": entry["displayName"] if entry else None,
            "target": entry["target"] if entry else "egpu", "sha256": active_sha, "state": "none", "evidence": "unknown", "loaded": None,
            "hashLink": {"kind": "none", "sourceSha256": None, "buildRecord": None}, "fallback": None, "runningSince": None}
    if obs.offroad:
      return base
    try:
      models = running_models(self.params, obs.model_v2, offroad=False, now_ns=obs.now_ns,
                              start_time=self.start_time, names=self.names)
    except Exception:
      models = None
    record = obs.record if obs.modeld_alive else None
    if record is None or models is None or models.get("running") not in ("big", "local"):
      big_state = (models or {}).get("big", {}).get("state") if models else None
      base.update(state="loading" if big_state == "loading" else "unknown", modelId=None, displayName=None, sha256=None)
      return base
    slot = models["running"]
    model = record[slot]
    loaded = {"file": model["file"], "sha256": model.get("sha256Full"), "loadedAt": model_apply._stamp_of(obs, model.get("loadedAt")),
              "modeldGeneration": record["generation"]}
    base.update(state="running", evidence="verified", loaded=loaded,
                runningSince=model_apply._stamp_of(obs, record.get("runningSince")))
    if slot == "big":
      full = model.get("sha256Full")
      entry = self.catalog.by_sha.get(full) if full else None
      base.update(target=entry["target"] if entry else "egpu", sha256=full, modelId=entry["modelId"] if entry else None,
                  displayName=entry["displayName"] if entry else models["big"].get("displayName"),
                  hashLink={"kind": "same_file" if full else "none", "sourceSha256": full, "buildRecord": None})
      return base
    # the comma model: named through its build record (7A: shown only, never switched here)
    source = model.get("sourceSha256")
    record_doc = None
    try:
      from openpilot.selfdrive.modeld.helpers import modeld_pkl_path
      from openpilot.kovapilot.vehicle.model_names import read_build_record
      if source is not None and read_build_source(modeld_pkl_path(False), model.get("sha256Full")) == source:
        record_doc = read_build_record(modeld_pkl_path(False))
    except Exception:
      record_doc = None
    base.update(target="comma", sha256=source, modelId=None, displayName=models["local"].get("displayName"),
                hashLink={"kind": "build_record" if source else "none", "sourceSha256": source,
                          "buildRecord": record_doc})
    code = model_apply.failure_code(record, (active or {}).get("sha256"), self.root)
    if code is not None:
      active_sha = (active or {}).get("sha256", self.builtin_sha)
      intended = self.catalog.by_sha.get(active_sha) if active_sha else None
      base["fallback"] = {"active": True, "reason": code, "target": "comma",
                          "intendedModelId": intended["modelId"] if intended else None,
                          "since": model_apply._stamp_of(obs, record.get("runningSince"))}
    return base

  def _actions(self, state: dict, authorized: bool) -> dict:
    if not authorized:
      return {key: {"allowed": False, "reason": "not_authorized"} for key in ("unschedule", "cancel", "retry")}
    nxt, job = state["next"], state["job"]
    if state["apply"]["state"] in ("loading", "trial"):
      unschedule = "already_applied"
    elif nxt is None:
      unschedule = "nothing_scheduled"
    elif nxt["kind"] == "revert":
      unschedule = "revert_not_cancellable"
    else:
      unschedule = None
    cancel = None if job is not None and job["phase"] in CANCELLABLE else "no_active_download"
    if job is not None and job["phase"] == "failed":
      retry = None if job["error"] and job["error"]["retryable"] else "not_retryable"
    else:
      retry = "nothing_to_retry"
    return {name: {"allowed": reason is None, "reason": reason}
            for name, reason in (("unschedule", unschedule), ("cancel", cancel), ("retry", retry))}

  def _job_public(self, job: dict | None) -> dict | None:
    if job is None:
      return None
    job = _public(job)
    progress = self._progress.get(job["jobId"])
    if progress is not None and job["phase"] in ("downloading", "verifying"):
      job.update(progress)
    total = job.get("totalBytes")
    job["progressKnown"] = total is not None
    job["progressPercent"] = round(100.0 * job["receivedBytes"] / total, 1) if total else None
    return job

  def _build(self, state: dict, obs: Observation, authorized: bool) -> dict:
    device = self._device()
    metered = device.get("networkMetered")
    storage = self._storage(state)
    models = []
    for entry in self.catalog.models:
      stored = self._stored(entry)
      reasons = self._reasons(entry, state, stored, storage["freeBytes"], metered)
      if not authorized:
        # a reader who is not the owner: the same list, nothing offered (the POST is 403 too; checker 12/02 19:58)
        reasons = ["not_authorized"] + reasons
      history = self._trial_history(state, entry["sha256"])
      active_sha = self._shown_sha(state)
      previous_sha = (state["previous"] or {}).get("sha256", self.builtin_sha)
      models.append({
        "modelId": entry["modelId"], "displayName": entry["displayName"], "version": entry["version"],
        "checkpoint": entry["checkpoint"], "target": entry["target"], "sizeBytes": entry["sizeBytes"],
        "sha256": entry["sha256"], "source": {"kind": entry["source"]["kind"], "host": entry["source"]["host"]},
        "license": dict(entry["license"]), "nav": entry["nav"], "stored": stored,
        "isCurrent": entry["sha256"] == active_sha, "isNext": state["next"] is not None and state["next"]["sha256"] == entry["sha256"],
        "isPrevious": entry["sha256"] == previous_sha,
        "selectable": not reasons, "unselectableReasons": reasons,
        "request": {"allowed": not reasons, "reason": reasons[0] if reasons else None,
                    # 판4: only a metered network stands in the way, so the driver's consent (allowMetered) is enough
                    "meteredConsentAllowed": reasons == ["metered_network"]},
        "trialHistory": history,
        "warning": {"code": "trial_failed_before", "message": TRIAL_WARNING} if history["failedBefore"] else None,
      })
    previous = state["previous"]
    previous_sha = (previous or {}).get("sha256", self.builtin_sha)
    prev_entry = self.catalog.by_sha.get(previous_sha) if previous_sha else None
    nxt = _public(state["next"])
    if nxt is not None:
      entry = self.catalog.by_sha.get(nxt["sha256"])
      nxt = {"modelId": nxt["modelId"], "displayName": entry["displayName"] if entry else None,
             "target": entry["target"] if entry else "egpu", "sha256": nxt["sha256"], "kind": nxt["kind"],
             "scheduledAt": nxt["scheduledAt"], "appliesAt": "next_ignition"}
    stamp = obs.stamp
    return {
      "schemaVersion": SCHEMA_VERSION,
      "revision": state["revision"],
      "clock": self.clock.clock(),
      "updatedAt": stamp,
      "catalog": {"source": "repo", "version": self.catalog.version, "commit": self._commit()},
      "device": {"offroad": obs.offroad, "parked": bool(self.parked()) if self.parked is not None else obs.offroad,
                 "networkMetered": metered if isinstance(metered, bool) else None},
      "hardware": {"egpuPresent": device.get("chestnutPresent") if isinstance(device.get("chestnutPresent"), bool) else None,
                   "egpuSeen": state["egpuSeen"]},
      "current": self._current(state, obs),
      "next": nxt,
      "previous": {"modelId": prev_entry["modelId"] if prev_entry else None,
                   "displayName": prev_entry["displayName"] if prev_entry else None, "sha256": previous_sha},
      "apply": _public(state["apply"]),
      "job": self._job_public(state["job"]),
      "storage": storage,
      "actions": self._actions(state, authorized),
      "models": models,
    }

  def _trial_history(self, state: dict, sha: str) -> dict:
    """The failed first-drive checks of this model on this comma (when, why, how many percent), oldest first."""
    failed = sha in state["trialFailed"]
    entry = (state.get("trialHistory") or {}).get(sha)
    items = entry.get("items") if isinstance(entry, dict) and isinstance(entry.get("items"), list) else []
    count = entry.get("count") if isinstance(entry, dict) and type(entry.get("count")) is int else 0
    return {"failedBefore": failed, "failureCount": max(count, len(items), 1 if failed else 0),
            "failures": copy.deepcopy(items)}

  def _commit(self) -> str | None:
    try:
      return self.commit()
    except Exception:
      return None

  @staticmethod
  def projection(document: dict) -> dict:
    """The fields whose change raises the revision (API_DRAFT 6-1)."""
    job = document["job"]
    current = document["current"]
    return {
      "job": None if job is None else {"jobId": job["jobId"], "phase": job["phase"], "error": job["error"], "pause": job["pause"]},
      "next": document["next"],
      "apply": {"state": document["apply"]["state"], "verdict": document["apply"]["verdict"]},
      "current": {"modelId": current["modelId"], "fallback": None if current["fallback"] is None else current["fallback"]["reason"]},
      "catalog": document["catalog"]["version"],
      "models": [(m["modelId"], m["selectable"], m["request"]["allowed"], m["request"]["meteredConsentAllowed"],
                  m["unselectableReasons"], m["trialHistory"]["failureCount"]) for m in document["models"]],
      "actions": {k: v["allowed"] for k, v in document["actions"].items()},
      "enough": document["storage"]["enough"],
    }

  def _finish_revision(self, state: dict, obs: Observation) -> dict:
    document = self._build(state, obs, True)
    if bump_revision(state, self.projection(document)):
      document["revision"] = state["revision"]
    return document

  def document(self, authorized: bool) -> dict:
    obs = self.observe(take_frames=False)
    with self.store.locked() as (state, _):
      self._finish_revision(state, obs)
      return self._build(state, obs, authorized)

  def job(self, job_id: str) -> dict | None:
    with self.store.locked() as (state, _):
      if state["job"] is not None and state["job"]["jobId"] == job_id:
        return self._job_public(state["job"])
      for job in state["jobs"]:
        if job["jobId"] == job_id:
          return self._job_public(job)
    return None

  # --- writes (API_DRAFT 4장, 6-2) ---------------------------------------------------------------------------------
  @staticmethod
  def validate(path: str, body) -> bool:
    if path not in REQUEST_FIELDS or not isinstance(body, dict):
      return False
    required, optional = REQUEST_FIELDS[path]
    if not required <= set(body) <= required | optional:
      return False
    if not isinstance(body["requestId"], str) or not 1 <= len(body["requestId"]) <= 64:
      return False
    if type(body["expectedRevision"]) is not int or body["expectedRevision"] < 0:
      return False
    if path == "/v1/models/request":
      if not isinstance(body["modelId"], str) or not isinstance(body["sha256"], str) or type(body["schedule"]) is not bool:
        return False
      if "allowMetered" in body and type(body["allowMetered"]) is not bool:
        return False
    if "jobId" in body and not isinstance(body["jobId"], str):
      return False
    return True

  def write(self, path: str, body, authorized: bool) -> tuple[int, dict]:
    if not self.validate(path, body):
      return 400, error_body("invalid_request")
    if not authorized:
      return 403, error_body("not_authorized")
    obs = self.observe(take_frames=False)
    digest = request_digest(path, body)
    with self.store.locked() as (state, requests):
      found, answer = find_request(requests, body["requestId"], digest, obs.stamp)
      if found == "same":
        return answer["status"], answer["body"]
      if found == "reused":
        return 409, error_body("request_id_reused")
      document = self._finish_revision(state, obs)
      if body["expectedRevision"] != state["revision"]:
        status, answer_body = 409, error_body("models_changed")
      else:
        status, answer_body = self._operate(path, body, state, obs, document)
        self._finish_revision(state, obs)
        if status < 300:
          answer_body["revision"] = state["revision"]
      save_request(requests, body["requestId"], digest, status, answer_body, obs.stamp)
    self._wake.set()
    return status, answer_body

  def _operate(self, path: str, body: dict, state: dict, obs: Observation, document: dict) -> tuple[int, dict]:
    if path == "/v1/models/request":
      return self._request(body, state, obs, document)
    if path == "/v1/models/cancel":
      return self._cancel_job(body, state, obs)
    if path == "/v1/models/retry":
      return self._retry(body, state, obs)
    error = model_apply.unschedule(state, self.root, obs.offroad and not obs.modeld_alive)
    if error is not None:
      return 409, error_body(error)
    return 200, {"next": None}

  def _request(self, body: dict, state: dict, obs: Observation, document: dict) -> tuple[int, dict]:
    entry = self.catalog.by_id.get(body["modelId"])
    if entry is None:
      return 404, error_body("unknown_model")
    if entry["sha256"] != body["sha256"]:
      return 409, error_body("models_changed")
    stored = self._stored(entry)
    metered = self._device().get("networkMetered")
    reasons = self._reasons(entry, state, stored, document["storage"]["freeBytes"], metered, bool(body.get("allowMetered")))
    if reasons:
      first = reasons[0]
      if first == "job_running":
        answer = error_body("job_running", jobId=state["job"]["jobId"])
        answer["jobId"] = state["job"]["jobId"]
        return 409, answer
      if first == "insufficient_space":
        return 507, error_body("insufficient_space")
      return 409, error_body("not_selectable", reason=first)
    if stored in ("builtin", "verified"):
      if body["schedule"]:
        model_apply.schedule(state, entry, obs.stamp, self.builtin_sha)
      nxt = self._build(state, obs, True)["next"]
      return 200, {"jobId": None, "next": nxt}
    job = {"jobId": str(uuid.uuid4()), "modelId": entry["modelId"], "sha256": entry["sha256"], "phase": "queued",
           "pause": None, "progressSeq": 0, "receivedBytes": library.partial_bytes(self.root, entry["sha256"]),
           "totalBytes": entry["sizeBytes"], "bytesPerSecond": 0, "scheduleOnComplete": body["schedule"],
           "resumable": library.partial_bytes(self.root, entry["sha256"]) > 0, "retryCount": 0,
           "startedAt": obs.stamp, "updatedAt": obs.stamp, "error": None, "_allowMetered": bool(body.get("allowMetered"))}
    self._archive(state)
    state["job"] = job
    return 202, {"jobId": job["jobId"], "job": self._job_public(job)}

  def _archive(self, state: dict) -> None:
    if state["job"] is not None:
      state["jobs"] = [j for j in state["jobs"] if j["jobId"] != state["job"]["jobId"]] + [state["job"]]
      state["jobs"] = state["jobs"][-JOBS_KEPT:]

  def _find_job(self, state: dict, job_id: str) -> dict | None:
    if state["job"] is not None and state["job"]["jobId"] == job_id:
      return state["job"]
    return next((j for j in state["jobs"] if j["jobId"] == job_id), None)

  def _cancel_job(self, body: dict, state: dict, obs: Observation) -> tuple[int, dict]:
    job = self._find_job(state, body["jobId"])
    if job is None:
      return 404, error_body("unknown_job")
    if job is not state["job"] or job["phase"] not in CANCELLABLE:
      return 409, error_body("job_not_cancellable")
    running = job["phase"] in ("downloading", "verifying")
    self._cancel.add(job["jobId"])
    if not running:
      library.remove_partial(self.root, job["sha256"])
    job.update(phase="cancelled", pause=None, resumable=False, bytesPerSecond=0, updatedAt=obs.stamp,
               receivedBytes=0 if not running else job["receivedBytes"])
    job["progressSeq"] += 1
    return 200, {"jobId": job["jobId"], "job": self._job_public(job)}

  def _retry(self, body: dict, state: dict, obs: Observation) -> tuple[int, dict]:
    job = self._find_job(state, body["jobId"])
    if job is None:
      return 404, error_body("unknown_job")
    if job is not state["job"] or job["phase"] != "failed" or not (job["error"] or {}).get("retryable"):
      return 409, error_body("not_retryable")
    job.update(phase="queued", error=None, updatedAt=obs.stamp, retryCount=job["retryCount"] + 1)
    job["progressSeq"] += 1
    self._retry_at = 0.0
    return 202, {"jobId": job["jobId"], "job": self._job_public(job)}

  # --- the download -------------------------------------------------------------------------------------------------
  def pause_reason(self, job: dict) -> str | None:
    if not self.offroad():
      return "onroad"
    device = self._device()
    network = device.get("networkType")
    if network is not None and str(network) == "none":
      return "no_network"
    if device.get("networkMetered") is True and not job.get("_allowMetered"):
      return "metered_network"
    return None

  def _set_job(self, job_id: str, **changes) -> dict | None:
    obs_stamp = self.clock.stamp()
    with self.store.locked() as (state, _):
      job = state["job"]
      if job is None or job["jobId"] != job_id:
        return None
      if job["phase"] == "cancelled" and changes.get("phase") not in (None, "cancelled"):
        return None
      before = (job["phase"], job.get("pause"))
      job.update(changes, updatedAt=obs_stamp)
      job["progressSeq"] += 1
      if changes.get("phase") == "pending_apply":
        entry = self.catalog.by_sha.get(job["sha256"])
        if entry is not None:
          model_apply.schedule(state, entry, obs_stamp, self.builtin_sha)
      if (job["phase"], job.get("pause")) != before:
        self._finish_revision(state, self.observe(take_frames=False))
      return copy.deepcopy(job)

  def download_once(self) -> bool:
    """One step of the download worker. True when it did something."""
    with self.store.locked() as (state, _):
      job = copy.deepcopy(state["job"])
    if job is None or job["phase"] not in ("queued", "downloading", "paused"):
      return False
    job_id = job["jobId"]
    reason = self.pause_reason(job)
    if reason is not None:
      pause = job.get("pause")
      if job["phase"] != "paused" or (pause or {}).get("reason") != reason:
        self._set_job(job_id, phase="paused", bytesPerSecond=0,
                      pause={"reason": reason, "autoResume": True, "since": self.clock.stamp()})
      return False
    if time.monotonic() < self._retry_at:
      return False
    entry = self.catalog.by_sha.get(job["sha256"])
    url = (entry or {}).get("source", {}).get("url")
    if entry is None or url is None:
      self._set_job(job_id, phase="failed", error=self._error(model_download.DownloadError("http_status", "no address")))
      return True
    self._set_job(job_id, phase="downloading", pause=None, error=None)
    self._rates.clear()
    last_write = [0.0]

    def should_stop() -> str | None:
      if job_id in self._cancel:
        return "cancelled"
      if self._stop.is_set():
        return "interrupted"
      return self.pause_reason(job)

    def progress(received: int, total: int | None) -> None:
      now = time.monotonic()
      self._rates.append((now, received))
      while self._rates and now - self._rates[0][0] > 5.0:
        self._rates.popleft()
      first_t, first_b = self._rates[0]
      rate = int((received - first_b) / (now - first_t)) if now - first_t > 0.2 else 0
      self._progress[job_id] = {"receivedBytes": received, "totalBytes": total, "bytesPerSecond": max(rate, 0)}
      if now - last_write[0] >= PROGRESS_WRITE_S:
        last_write[0] = now
        self._set_job(job_id, receivedBytes=received, bytesPerSecond=max(rate, 0), resumable=received > 0)

    model_download.lower_priority()
    try:
      model_download.download(self.root, job["sha256"], entry["sizeBytes"], url, should_stop=should_stop, progress=progress,
                              opener=self.opener, free=self.free, reserve=self.reserve,
                              date_valid=lambda: self.clock.stamp()["unixMs"] is not None)
      self._set_job(job_id, phase="verifying", receivedBytes=entry["sizeBytes"], bytesPerSecond=0)
      model_download.verify(self.root, job["sha256"], entry["sizeBytes"], should_stop=should_stop)
    except model_download.Stopped as stop:
      self._progress.pop(job_id, None)
      if stop.reason == "cancelled":
        library.remove_partial(self.root, job["sha256"])
        self._cancel.discard(job_id)
        self._set_job(job_id, phase="cancelled", receivedBytes=0, bytesPerSecond=0, resumable=False)
      elif stop.reason == "interrupted":
        pass  # recover() at the next start
      else:
        have = library.partial_bytes(self.root, job["sha256"])
        self._set_job(job_id, phase="paused", bytesPerSecond=0, receivedBytes=have, resumable=have > 0,
                      pause={"reason": stop.reason, "autoResume": True, "since": self.clock.stamp()})
      return True
    except model_download.DownloadError as error:
      self._progress.pop(job_id, None)
      have = library.partial_bytes(self.root, job["sha256"])
      with self.store.locked() as (state, _):
        current = state["job"]
        retries = current["retryCount"] if current and current["jobId"] == job_id else 0
        auto = current.get("_autoRetries", 0) if current else 0
      if error.retryable and auto < AUTO_RETRIES:
        self._retry_at = time.monotonic() + RETRY_DELAYS[auto]
        self._set_job(job_id, phase="queued", receivedBytes=have, resumable=have > 0, bytesPerSecond=0,
                      retryCount=retries + 1, _autoRetries=auto + 1)
      else:
        self._set_job(job_id, phase="failed", receivedBytes=have, resumable=error.retryable and have > 0, bytesPerSecond=0,
                      error=self._error(error))
      return True
    self._progress.pop(job_id, None)
    self._set_job(job_id, phase="pending_apply" if job["scheduleOnComplete"] else "downloaded", bytesPerSecond=0,
                  receivedBytes=entry["sizeBytes"], resumable=False, _autoRetries=0)
    return True

  @staticmethod
  def _error(error: model_download.DownloadError) -> dict:
    return {"code": error.code, "retryable": error.retryable, "message": error.message}

  def _download_loop(self) -> None:
    while not self._stop.is_set():
      try:
        worked = self.download_once()
      except Exception:
        self._log("model download step failed")
        worked = False
      if not worked:
        self._wake.wait(2.0)
        self._wake.clear()

  def _log(self, message: str) -> None:
    try:
      from openpilot.common.swaglog import cloudlog
      cloudlog.exception(message)
    except Exception:
      pass
