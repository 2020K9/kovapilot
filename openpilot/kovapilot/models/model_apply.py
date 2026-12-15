"""Apply a chosen eGPU model at the next ignition, judge it, and go back to the previous one on failure (PLAN 6장 5·6).

KOVA kova_modelsel_impl_1202 (janpoo6427 2026-12-02 18:41, 정할 것 1A·3B·8A + 'the applied model stays until the driver
chooses another'):
- next ignition = the car is switched off (offroad) and on again: active.json changes only after 10 s offroad with no
  modeld alive, so the modeld of the next onroad loads the new file (no reboot).
- the verdict is kovapilot's: the sha256 modeld measured of the file it loaded must be the chosen sha256 (same_file),
  with runtime evidence (modeld alive, modelV2 big after the load), then a first-drive check of 10 minutes summed over
  ignitions. Any single ignition with more than 1 % dropped frames or more than 1 % model runs over 50 ms fails it.
- a failed load (load_failed, load_timeout, sha_mismatch, file_missing, egpu_absent): this ignition runs the comma model
  (modeld does that already), the next ignition the previous big model. A slow model (frame_drop): this drive keeps
  it (the existing 1 % rule disengages), the next ignition the previous big model. The previous model failing too is
  revert_failed and nothing changes by itself after that.
- after 'applied' nothing changes the selection by itself (a later failed ignition only shows current.fallback).
- a model that failed its check on this comma can be chosen again by the driver (janpoo6427 2026-12-02 20:00 1=B):
  the app gets its failure history as a warning, the new choice is checked again from the start with the same limits,
  and failing again goes back to the previous model again. Nothing schedules it again by itself.
KOVA: 다음 시동 적용·판정·실패 복귀. 적용된 모델은 운전자가 새로 고르기 전까지 그대로(실패 표시만).
KOVA: 첫 주행 검사에 실패한 모델도 다시 고를 수 있음(경고용 실패 기록), 다시 처음부터 같은 기준으로 검사, 저절로 다시 예약 안 함.
"""
from __future__ import annotations

import copy
from dataclasses import dataclass, field

from openpilot.kovapilot.models import model_library as library
from openpilot.kovapilot.models.model_state import add_trial_failure, empty_apply

SWAP_OFFROAD_MS = 10_000
FALLBACK_STABLE_MS = 15_000
TRIAL_SECONDS = 600
FRAME_SECONDS = 0.05
MIN_JUDGE_FRAMES = 600   # 30 s of an ignition before its ratios are judged while driving
MIN_END_FRAMES = 200     # an ignition shorter than this is not judged on its own at its end
LIMIT_PERCENT = 1.0
SLOW_MS = 50.0

VERDICTS = {"none": "none", "pending": "pending", "loading": "pending_confirm", "trial": "pending_confirm",
            "applied": "applied", "failed": "failed", "reverting": "revert_pending_confirm", "reverted": "reverted",
            "revert_failed": "revert_failed"}
FAILURE_DETAIL = {"load_failed": "새 모델을 올리지 못함", "load_timeout": "60초 안에 새 모델을 올리지 못함",
                  "sha_mismatch": "올린 파일 확인값이 고른 모델과 다름", "file_missing": "모델 파일이 없음",
                  "frame_drop": "첫 주행에서 모델이 느림", "egpu_absent": "시동 때 eGPU가 없음"}
LOAD_FAILURES = ("load_failed", "load_timeout", "sha_mismatch", "file_missing", "egpu_absent")


@dataclass
class Frames:
  """modelV2 counts since the last tick (only big model frames after the warm-up)."""
  frames: int = 0
  dropped: int = 0
  slow: int = 0
  max_ms: float = 0.0


@dataclass
class Observation:
  offroad: bool
  offroad_ms: int | None          # how long offroad has lasted (monotonic ms), None onroad
  record: dict | None             # KovaModelProvenance when valid
  modeld_alive: bool              # the pid in record runs with the same start time
  model_v2: tuple[int, bool] | None
  now_ns: int
  stamp: dict
  frames: Frames = field(default_factory=Frames)


def _model(entry: dict | None) -> dict | None:
  return None if entry is None else {"modelId": entry.get("modelId"), "sha256": entry.get("sha256")}


def _sha(model: dict | None, builtin_sha: str | None) -> str | None:
  return builtin_sha if model is None else model["sha256"]


def evidence(obs: Observation) -> bool:
  """vehicle_info.py rule: modeld alive, modelV2 within 1 s, sent after the big model was loaded and ran, big true."""
  record = obs.record
  if record is None or not obs.modeld_alive or obs.model_v2 is None or record.get("running") != "big":
    return False
  log_time, big = obs.model_v2
  big_slot = record["big"]
  loaded_at, since = big_slot.get("loadedAt"), record.get("runningSince")
  return (bool(big) and loaded_at is not None and since is not None and 0 <= obs.now_ns - log_time <= 1_000_000_000
          and log_time > max(loaded_at, since))


def failure_code(record: dict, selected: str | None, root) -> str | None:
  """Why the big model of this modeld does not run, or None while it may still come."""
  big = record["big"]
  state = big.get("state")
  if state == "not_detected":
    return "egpu_absent"
  if state == "not_built":
    if selected is not None and not library.model_path(root, selected).is_file():
      return "file_missing"
    return "load_failed"
  if state == "failed":
    reason = big.get("failure")
    return reason if reason in LOAD_FAILURES else "load_failed"
  return None


def _stamp_of(obs: Observation, monotonic_ns: int | None) -> dict | None:
  if monotonic_ns is None:
    return None
  stamp = dict(obs.stamp)
  delta_ms = (obs.now_ns - monotonic_ns) // 1_000_000
  stamp["monotonicMs"] = monotonic_ns // 1_000_000
  if stamp["unixMs"] is not None:
    stamp["unixMs"] -= delta_ms
  return stamp


def _set(apply: dict, state: str, **changes) -> None:
  apply["state"] = state
  apply["verdict"] = changes.pop("verdict", VERDICTS[state])
  apply.update(changes)


class Judge:
  """Runs once a second in the Gateway (model_service.py) on the state under its lock."""

  def __init__(self, root, builtin_sha: str | None, catalog_ids: dict[str, str]):
    self.root = root
    self.builtin_sha = builtin_sha
    self.catalog_ids = catalog_ids   # sha256 -> modelId

  # --- helpers ------------------------------------------------------------------------------------------------------
  def _id(self, sha: str | None) -> str | None:
    return self.catalog_ids.get(sha) if sha else None

  def _schedule_revert(self, state: dict, obs: Observation) -> None:
    target = state["work"].get("revertTo")
    state["next"] = {"modelId": target["modelId"] if target else self._id(self.builtin_sha),
                     "sha256": _sha(target, self.builtin_sha), "kind": "revert", "scheduledAt": obs.stamp,
                     "appliesAt": "next_ignition", "_store": target}
    state["work"]["swapped"] = False

  def _fail(self, state: dict, obs: Observation, code: str, this_ignition: str, verdict: str = "failed", **numbers) -> None:
    apply, work = state["apply"], state["work"]
    sha = apply.get("expectedSourceSha256")
    if work.get("kind") == "revert":
      _set(apply, "revert_failed", reason=code,
           failure={"code": code, "at": obs.stamp, "detail": FAILURE_DETAIL[code], "frameDropPerc": numbers.get("frameDropPerc"),
                    "thisIgnition": this_ignition, "nextIgnition": "previous_model"})
      work["kind"] = None
      state["next"] = None
      return
    _set(apply, "failed", verdict=verdict, reason=code,
         failure={"code": code, "at": obs.stamp, "detail": FAILURE_DETAIL[code], "frameDropPerc": numbers.get("frameDropPerc"),
                  "thisIgnition": this_ignition, "nextIgnition": "previous_model"})
    if "slowFramePerc" in numbers:
      apply["failure"]["slowFramePerc"] = numbers["slowFramePerc"]
    if sha:
      # janpoo 2026-12-02 20:00 1=B: kept as history for the app's warning; the model can be chosen again and is then
      # checked again from the start with the same limits
      trial = apply.get("trial") or {}
      add_trial_failure(state, sha, {"at": obs.stamp, "code": code, "detail": FAILURE_DETAIL[code],
                                     "frameDropPerc": numbers.get("frameDropPerc"), "slowFramePerc": numbers.get("slowFramePerc"),
                                     "maxExecutionMs": trial.get("maxExecutionMs"), "passedSeconds": trial.get("passedSeconds"),
                                     "thisIgnition": this_ignition})
    if apply.get("trial"):
      apply["trial"] = None
    work.pop("counts", None)
    self._schedule_revert(state, obs)

  # --- the tick -----------------------------------------------------------------------------------------------------
  def tick(self, state: dict, obs: Observation) -> None:
    record = obs.record if obs.modeld_alive else None
    if record is not None and record.get("running") == "big" and evidence(obs):
      state["egpuSeen"] = True
    self._swap(state, obs)
    self._ignition(state, obs, record)

  def _swap(self, state: dict, obs: Observation) -> None:
    nxt, work = state["next"], state["work"]
    if nxt is None or work.get("swapped"):
      return
    if not obs.offroad or obs.offroad_ms is None or obs.offroad_ms < SWAP_OFFROAD_MS or obs.modeld_alive:
      return
    store = nxt.get("_store")
    target_sha = store["sha256"] if store else None
    if target_sha is not None and not library.is_verified(self.root, target_sha):
      # the chosen file went away before it was used: nothing changes, the model now stays
      apply = state["apply"]
      state["next"] = None
      if work.get("kind") == "revert":
        _set(apply, "revert_failed", reason="file_missing",
             failure={"code": "file_missing", "at": obs.stamp, "detail": FAILURE_DETAIL["file_missing"], "frameDropPerc": None,
                      "thisIgnition": "small_model", "nextIgnition": "previous_model"})
      else:
        _set(apply, "failed", reason="file_missing",
             failure={"code": "file_missing", "at": obs.stamp, "detail": FAILURE_DETAIL["file_missing"], "frameDropPerc": None,
                      "thisIgnition": "same_model_continues", "nextIgnition": "previous_model"})
      work["kind"] = None
      return
    if "fromActive" not in work:
      work["fromActive"] = copy.deepcopy(state["active"])
    library.write_active(self.root, target_sha, store["modelId"] if store else None)
    state["active"] = _model(store)
    work.update(swapped=True, baseline=(obs.record or {}).get("generation"), expected=_sha(store, self.builtin_sha),
                kind=nxt["kind"])

  def _ignition(self, state: dict, obs: Observation, record: dict | None) -> None:
    apply, work = state["apply"], state["work"]
    if record is None or obs.offroad:
      self._end_ignition(state, obs)
      return
    generation = record.get("generation")
    big = record["big"]
    selected = big.get("selectedSha256")
    active_sha = _sha(state["active"], self.builtin_sha)

    # the first modeld after the swap
    if work.get("swapped") and state["next"] is not None and generation != work.get("baseline"):
      if selected != (state["active"] or {}).get("sha256"):
        return  # this modeld read active.json before the swap: the next ignition uses the new model
      state["next"] = None
      work.pop("fromActive", None)
      work.update(swapped=False, generation=generation, fallbackSince=None)
      if work.get("kind") == "revert":
        _set(apply, "reverting", reason="no_runtime_evidence", loadedSha256=None, loadedAt=None)
      else:
        _set(apply, "loading", reason="no_runtime_evidence", loadedSha256=None, loadedAt=None)
    elif apply["state"] == "trial" and generation != work.get("generation"):
      # the same model at a later ignition: the check goes on (8A)
      self._end_ignition(state, obs)
      work.update(generation=generation, fallbackSince=None)
      _set(apply, "trial", reason="no_runtime_evidence")
      apply["trial"]["ignitions"] += 1
    elif apply["state"] in ("loading", "reverting") and generation != work.get("generation"):
      # the one retry modeld makes with an onroad cycle (ChestnutRetry): the same plan, a new modeld
      work.update(generation=generation, fallbackSince=None)

    if apply["state"] not in ("loading", "trial", "reverting") or generation != work.get("generation"):
      return
    expected = active_sha

    # a big model that did not come: this ignition runs the comma model
    code = failure_code(record, (state["active"] or {}).get("sha256"), self.root)
    if code is not None:
      if record.get("running") == "local":
        since = work.get("fallbackSince")
        if since is None:
          work["fallbackSince"] = obs.now_ns // 1_000_000
        elif obs.now_ns // 1_000_000 - since >= FALLBACK_STABLE_MS:
          # stable: not the one retry modeld makes with an onroad cycle (ChestnutRetry)
          self._fail(state, obs, code, "small_model")
      return
    work["fallbackSince"] = None
    if record.get("running") != "big":
      return
    loaded = big.get("sha256Full")
    if loaded is None:
      apply["reason"] = "hash_link_missing"
      return
    apply["loadedSha256"] = loaded
    apply["loadedAt"] = _stamp_of(obs, big.get("loadedAt"))
    if loaded != expected:
      self._fail(state, obs, "sha_mismatch", "same_model_continues", verdict="mismatch")
      if apply["state"] == "failed":
        apply["reason"] = "loaded_other_model"
      return
    if not evidence(obs):
      apply["reason"] = "no_runtime_evidence"
      return
    if apply["state"] == "reverting":
      _set(apply, "reverted", reason=None)
      work["kind"] = None
      return
    if apply["state"] == "loading":
      _set(apply, "trial", reason="trial_running",
           trial={"requiredSeconds": TRIAL_SECONDS, "passedSeconds": 0, "ignitions": 1, "countMode": "cumulative",
                  "frameDropPerc": 0.0, "slowFramePerc": 0.0, "maxExecutionMs": 0.0})
      work["counts"] = {"frames": 0, "dropped": 0, "slow": 0, "maxMs": 0.0}
      work["ignition"] = {"generation": generation, "frames": 0, "dropped": 0, "slow": 0}
    apply["reason"] = "trial_running"
    self._count(state, obs, generation)

  def _count(self, state: dict, obs: Observation, generation: str) -> None:
    apply, work = state["apply"], state["work"]
    counts = work.setdefault("counts", {"frames": 0, "dropped": 0, "slow": 0, "maxMs": 0.0})
    ignition = work.get("ignition")
    if ignition is None or ignition.get("generation") != generation:
      ignition = work["ignition"] = {"generation": generation, "frames": 0, "dropped": 0, "slow": 0}
    f = obs.frames
    for bucket in (counts, ignition):
      bucket["frames"] += f.frames
      bucket["dropped"] += f.dropped
      bucket["slow"] += f.slow
    counts["maxMs"] = max(counts["maxMs"], f.max_ms)
    trial = apply["trial"]
    trial["passedSeconds"] = int(counts["frames"] * FRAME_SECONDS)
    trial["frameDropPerc"] = _percent(counts["dropped"], counts["frames"] + counts["dropped"])
    trial["slowFramePerc"] = _percent(counts["slow"], counts["frames"])
    trial["maxExecutionMs"] = round(counts["maxMs"], 2)
    if ignition["frames"] >= MIN_JUDGE_FRAMES and self._too_slow(state, obs, ignition):
      return
    if counts["frames"] * FRAME_SECONDS >= TRIAL_SECONDS:
      if self._too_slow(state, obs, counts):
        return
      _set(apply, "applied", reason=None)
      state["previous"] = copy.deepcopy(work.get("revertTo"))
      state["confirmed"] = copy.deepcopy(state["active"])
      work.clear()

  def _too_slow(self, state: dict, obs: Observation, bucket: dict) -> bool:
    drop = _percent(bucket["dropped"], bucket["frames"] + bucket["dropped"])
    slow = _percent(bucket["slow"], bucket["frames"])
    if drop > LIMIT_PERCENT or slow > LIMIT_PERCENT:
      self._fail(state, obs, "frame_drop", "same_model_continues", frameDropPerc=drop, slowFramePerc=slow)
      return True
    return False

  def _end_ignition(self, state: dict, obs: Observation) -> None:
    """An ignition of the check ended (offroad or a new modeld): judge it alone when it was long enough."""
    work = state["work"]
    ignition = work.get("ignition")
    if state["apply"]["state"] != "trial" or ignition is None:
      return
    work["ignition"] = None
    if ignition["frames"] >= MIN_END_FRAMES:
      self._too_slow(state, obs, ignition)


def _percent(part: int, whole: int) -> float:
  return round(100.0 * part / whole, 3) if whole > 0 else 0.0


def schedule(state: dict, entry: dict, stamp: dict, builtin_sha: str | None) -> None:
  """The driver chose entry for the next ignition (switch). The previous model to go back to is the last applied one."""
  store = None if entry["source"]["kind"] == "builtin" else {"modelId": entry["modelId"], "sha256": entry["sha256"]}
  old = state["work"]
  state["work"] = {"kind": "switch", "revertTo": copy.deepcopy(state["confirmed"])}
  if "fromActive" in old:
    # active.json was already changed for a plan not used yet: unschedule goes back to what ran before it
    state["work"]["fromActive"] = old["fromActive"]
  state["next"] = {"modelId": entry["modelId"], "sha256": entry["sha256"], "kind": "switch", "scheduledAt": stamp,
                   "appliesAt": "next_ignition", "_store": store}
  state["apply"] = empty_apply()
  _set(state["apply"], "pending", modelId=entry["modelId"], expectedSourceSha256=entry["sha256"],
       reason="waiting_for_next_ignition")


def unschedule(state: dict, root, offroad_no_modeld: bool) -> str | None:
  """Drop the switch planned for the next ignition. Returns an error code or None."""
  nxt, work = state["next"], state["work"]
  if state["apply"]["state"] in ("loading", "trial"):
    return "already_applied"
  if nxt is None:
    return "nothing_scheduled"
  if nxt["kind"] == "revert":
    return "revert_not_cancellable"
  if "fromActive" in work:
    if not offroad_no_modeld:
      return "already_applied"
    back = work.get("fromActive")
    library.write_active(root, back["sha256"] if back else None, back["modelId"] if back else None)
    state["active"] = copy.deepcopy(back)
  state["next"] = None
  state["work"] = {}
  state["apply"] = empty_apply()
  return None
