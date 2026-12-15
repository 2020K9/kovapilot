"""KOVA kova_modelsel_impl_1202: model selection service — state, revision, requestId, download job, next-ignition
apply, verdict, first-drive check, revert, and that the applied model stays (kovapilot/models/model_service.py,
model_apply.py, model_state.py). Fake modeld record, fake clocks, fake server; no real model, no comma.

janpoo6427 2026-12-02 18:41: 1A next ignition without reboot, 3B 1 % dropped frames or 1 % runs over 50 ms fail,
5A download offroad only, 6A three kept, 8A the 10 minutes summed over ignitions, and the applied model stays
until the driver chooses another — after an ignition, a reboot, a Gateway restart or an app reconnect. That
persistence is tested apart from the revert after a failed apply.
KOVA: 모델 고르기 서비스 시험. 영속성(운전자가 새로 고르기 전까지 그대로)과 실패 복귀를 따로 시험."""
import copy
import hashlib
import json

import pytest

from openpilot.kovapilot.models import model_library as library
from openpilot.kovapilot.models.catalog import parse_catalog
from openpilot.kovapilot.models.model_service import FrameCounter, ModelService
from openpilot.kovapilot.models.model_state import STATE_FILE
from openpilot.kovapilot.models.timebase import Clock
from openpilot.kovapilot.tests.test_model_download import BLOB, SHA, FakeServer
from openpilot.kovapilot.vehicle.model_provenance import PARAM

FAIRY = "e62c2ae933bd6d3e7a4b3c548a8b6b90ebf9aee7420bb9cbafbd2b2e1e9379bc"
N16 = "52205044e136efb64a6a841c9b016cf35b1db81186dd0f941b62eee5ebdcde24"
TEST_ID = f"test-model-{SHA[:8]}"
PID, START = 4321, 777
LOCAL_FULL = "a" * 64
GB = 1024 ** 3


def _catalog(url):
  base = {"version": "v", "checkpoint": None, "target": "egpu", "license": {"status": "known", "name": "MIT"}, "nav": False,
          "retired": False, "warp": "same", "evidence": {"repository": "t", "commit": "0", "title": "t"}}
  catalog = parse_catalog({"version": 1, "catalogVersion": "test.1", "models": [
    {**base, "modelId": "fairy-tale-e62c2ae9", "displayName": "Fairy Tale Model", "sizeBytes": 764592225, "sha256": FAIRY,
     "source": {"kind": "builtin", "host": None, "url": None}, "runtime": {"status": "builtin", "tinygrad": None}},
    {**base, "modelId": TEST_ID, "displayName": "Test Model", "sizeBytes": len(BLOB), "sha256": SHA,
     "source": {"kind": "comma-lfs", "host": "127.0.0.1", "url": "https://127.0.0.1/model"}, "runtime": {"status": "same_tinygrad", "tinygrad": None}},
    {**base, "modelId": "n16-nav-52205044", "displayName": "N16 Nav", "sizeBytes": 822465506, "sha256": N16, "nav": True,
     "source": {"kind": "third-party", "host": "upload.shind0.synology.me", "url": None},
     "license": {"status": "unknown", "name": None}, "runtime": {"status": "unverified", "tinygrad": None}},
  ]})
  assert len(catalog.models) == 3
  # the list only takes https; the fake server of the test is plain http on the loopback
  catalog.by_id[TEST_ID]["source"]["url"] = url
  return catalog


class FakeParams:
  def __init__(self):
    self.values = {}

  def get(self, key, *a, **k):
    return copy.deepcopy(self.values.get(key))

  def get_bool(self, key, *a, **k):
    return bool(self.values.get(key))

  def put(self, key, value, *a, **k):
    self.values[key] = json.loads(json.dumps(value))


class Rig:
  """One comma: clocks, ignition, modeld record and modelV2 frames, all fake. service() is one Gateway process."""

  def __init__(self, tmp_path, url):
    self.root = tmp_path / "kova_models"
    self.url = url
    self.params = FakeParams()
    self.mono = 10_000 * 10 ** 9
    self.wall = 1_795_166_411.0
    self.boot = "boot-1"
    self.offroad = True
    self.device = {"networkType": "wifi", "networkMetered": False, "chestnutPresent": True}
    self.alive = False
    self.free = 100 * GB
    self.frame_id = 0
    self.generation = 0
    self.counter = FrameCounter()
    self.catalog = _catalog(url)

  def service(self):
    clock = Clock(wall=lambda: self.wall, monotonic_ns=lambda: self.mono, boot_id=lambda: self.boot,
                  valid=lambda now: True, synced=lambda: None)
    self.counter = FrameCounter()
    return ModelService(self.params, root=self.root, catalog=self.catalog, clock=clock, offroad=lambda: self.offroad,
                        device_state=lambda: self.device, counter=self.counter,
                        start_time=lambda pid: START if self.alive and pid == PID else None, free=lambda root: self.free,
                        monotonic_ns=lambda: self.mono, commit=lambda: "c" * 40)

  def advance(self, ms):
    self.mono += ms * 1_000_000
    self.wall += ms / 1000

  def reboot(self):
    """Power cycle: a new boot id, a new monotonic clock, the params record cleared by the manager."""
    self.boot = f"boot-{int(self.wall)}"
    self.mono = 5 * 10 ** 9
    self.params.values.pop(PARAM, None)
    self.alive = False
    self.offroad = True

  def park(self, svc, seconds=12):
    """Ignition off: modeld stops (its record stays in params), then some seconds offroad."""
    self.offroad = True
    self.alive = False
    for _ in range(seconds):
      self.advance(1000)
      svc.tick()

  def ignition(self, svc, *, big_sha=None, big_state="running", failure=None, running=None, use_active=True):
    """Ignition on: a new modeld loads the model active.json names (like helpers.selected_big_model)."""
    self.offroad = False
    self.alive = True
    self.generation += 1
    active = library.read_active(self.root) if use_active else None
    selected = active["sha256"] if active else None
    if big_sha is None and big_state == "running":
      big_sha = selected or FAIRY
    running = running or ("big" if big_state == "running" else "local")
    self.advance(2000)
    loaded_at = self.mono
    big = {"file": "big_driving_tinygrad.pkl" if big_state in ("running", "loaded", "failed", "loading") else None,
           "sha256": big_sha[:12] if big_sha and big_state == "running" else None,
           "sha256Full": big_sha if big_state == "running" else None, "sourceSha256": None, "state": big_state,
           "loadedAt": loaded_at if big_state == "running" else None}
    if selected is not None:
      big["selectedSha256"] = selected
    if failure is not None:
      big["failure"] = failure
    local = {"file": "driving_tinygrad.pkl", "sha256": LOCAL_FULL[:12], "sha256Full": LOCAL_FULL, "sourceSha256": None,
             "state": "running" if running == "local" else "loaded", "loadedAt": loaded_at}
    self.params.values[PARAM] = {"version": 1, "generation": f"gen-{self.generation}", "pid": PID, "pidStartTime": START,
                                 "running": running, "runningSince": loaded_at + 1, "local": local, "big": big}
    self.advance(10)
    svc.tick()

  def drive(self, svc, seconds, *, drop_every=0, slow_every=0, big=True):
    """seconds of 20 Hz modelV2 (drop_every: one camera frame skipped every n frames; slow_every: one run over 50 ms)."""
    n = 0
    for _ in range(seconds):
      for i in range(20):
        n += 1
        self.frame_id += 2 if drop_every and n % drop_every == 0 else 1
        slow = slow_every and n % slow_every == 0
        self.counter.add(self.mono + i * 50_000_000, big, self.frame_id, 0.06 if slow else 0.038)
      self.advance(1000)
      svc.tick()


def _req(svc, path, **body):
  doc = svc.document(True)
  body.setdefault("requestId", hashlib.sha256(json.dumps([path, body, doc["revision"]], sort_keys=True).encode()).hexdigest()[:32])
  body.setdefault("expectedRevision", doc["revision"])
  return svc.write(f"/v1/models/{path}", body, True)


def _choose(svc, model_id=TEST_ID, sha=SHA, schedule=True, **extra):
  return _req(svc, "request", modelId=model_id, sha256=sha, schedule=schedule, **extra)


def _model(doc, model_id):
  return next(m for m in doc["models"] if m["modelId"] == model_id)


@pytest.fixture
def rig(tmp_path):
  server = FakeServer()
  yield Rig(tmp_path, server.url)
  server.close()


def _seen_egpu(rig, svc):
  rig.ignition(svc)  # the bundled model on the eGPU once
  rig.drive(svc, 2)
  rig.park(svc)


def _downloaded(rig, svc):
  _seen_egpu(rig, svc)
  status, body = _choose(svc)
  assert status == 202
  svc.download_once()
  return body


def _applied(rig, svc):
  _downloaded(rig, svc)
  rig.park(svc)
  rig.ignition(svc)
  rig.drive(svc, 610)
  rig.park(svc)
  doc = svc.document(True)
  assert doc["apply"]["verdict"] == "applied", doc["apply"]
  return doc


# --- list and first state ---------------------------------------------------------------------------------------
def test_first_document_shows_the_bundled_model_and_why_others_cannot_be_chosen(rig):
  svc = rig.service()
  doc = svc.document(True)
  assert doc["schemaVersion"] == 1 and doc["catalog"] == {"source": "repo", "version": "test.1", "commit": "c" * 40}
  assert doc["current"]["modelId"] == "fairy-tale-e62c2ae9" and doc["current"]["state"] == "none"
  assert doc["next"] is None and doc["job"] is None and doc["apply"]["state"] == doc["apply"]["verdict"] == "none"
  assert doc["previous"]["modelId"] == "fairy-tale-e62c2ae9"
  assert _model(doc, "fairy-tale-e62c2ae9")["unselectableReasons"] == ["already_current", "egpu_not_seen"]
  assert _model(doc, TEST_ID)["unselectableReasons"] == ["egpu_not_seen"]
  assert _model(doc, "n16-nav-52205044")["unselectableReasons"][:3] == ["license_unknown", "runtime_unverified",
                                                                         "nav_inputs_unsupported"]
  assert _model(doc, "n16-nav-52205044")["request"] == {"allowed": False, "reason": "license_unknown",
                                                         "meteredConsentAllowed": False}
  assert doc["storage"]["reserveBytes"] == 5 * GB + 256 * 1024 ** 2 and doc["storage"]["maxStoredModels"] == 3
  assert set(doc["clock"]) == {"dateValid", "synced", "syncSource", "bootId", "monotonicMs", "unixMs"}
  assert doc["clock"]["synced"] is False and doc["updatedAt"]["unixSynced"] is False
  status, body = _choose(svc)
  assert status == 409 and body["error"] == {"code": "not_selectable", "message": body["error"]["message"],
                                             "retryable": False, "reason": "egpu_not_seen"}


def test_egpu_seen_once_unlocks_the_official_model(rig):
  svc = rig.service()
  _seen_egpu(rig, svc)
  doc = svc.document(True)
  assert doc["hardware"]["egpuSeen"] is True
  assert _model(doc, TEST_ID)["selectable"] is True
  assert _model(doc, "n16-nav-52205044")["selectable"] is False


# --- download job ---------------------------------------------------------------------------------------------
def test_download_waits_offroad_pauses_onroad_and_resumes(rig, monkeypatch):
  from openpilot.kovapilot.models import model_download
  monkeypatch.setattr(model_download, "CHUNK", 64 * 1024)
  svc = rig.service()
  _seen_egpu(rig, svc)
  status, body = _choose(svc)
  assert status == 202 and body["job"]["phase"] == "queued" and body["job"]["scheduleOnComplete"] is True
  rig.offroad = False
  svc.download_once()
  job = svc.document(True)["job"]
  assert job["phase"] == "paused" and job["pause"]["reason"] == "onroad" and job["pause"]["autoResume"] is True
  assert job["error"] is None
  # ignition on in the middle of the download: stops with the part kept
  rig.offroad = True
  calls = []
  original = svc.pause_reason

  def onroad_after(job):
    calls.append(1)
    return "onroad" if len(calls) > 4 else original(job)
  svc.pause_reason = onroad_after
  svc.download_once()
  job = svc.document(True)["job"]
  assert job["phase"] == "paused" and job["pause"]["reason"] == "onroad" and 0 < job["receivedBytes"] < len(BLOB)
  assert job["resumable"] is True
  svc.pause_reason = original
  svc.download_once()
  doc = svc.document(True)
  assert doc["job"]["phase"] == "pending_apply" and doc["job"]["progressPercent"] == 100.0
  assert doc["next"]["modelId"] == TEST_ID and doc["next"]["kind"] == "switch" and doc["next"]["appliesAt"] == "next_ignition"
  assert doc["apply"]["state"] == "pending" and doc["apply"]["reason"] == "waiting_for_next_ignition"
  assert _model(doc, TEST_ID)["stored"] == "verified" and _model(doc, TEST_ID)["unselectableReasons"] == ["already_next"]


def test_metered_network_needs_allow_and_pauses_without_it(rig):
  svc = rig.service()
  _seen_egpu(rig, svc)
  rig.device["networkMetered"] = True
  status, body = _choose(svc)
  assert status == 409 and body["error"]["reason"] == "metered_network"
  status, body = _choose(svc, allowMetered=True)
  assert status == 202
  svc.download_once()
  assert svc.document(True)["job"]["phase"] == "pending_apply"


def test_metered_network_pauses_a_job_without_allow(rig):
  svc = rig.service()
  _seen_egpu(rig, svc)
  assert _choose(svc)[0] == 202
  rig.device["networkMetered"] = True
  svc.download_once()
  job = svc.document(True)["job"]
  assert job["phase"] == "paused" and job["pause"]["reason"] == "metered_network"
  rig.device["networkMetered"] = False
  svc.download_once()
  assert svc.document(True)["job"]["phase"] == "pending_apply"


def test_metered_consent_only_when_metered_is_the_only_reason(rig):
  # API 판4 (노비 18:5x): meteredConsentAllowed true only when metered_network is the one reason
  svc = rig.service()
  _seen_egpu(rig, svc)
  doc = svc.document(True)
  assert _model(doc, TEST_ID)["request"] == {"allowed": True, "reason": None, "meteredConsentAllowed": False}
  rev = doc["revision"]
  rig.device["networkMetered"] = True
  doc = svc.document(True)
  assert doc["revision"] > rev  # the consent flag changed
  assert _model(doc, TEST_ID)["request"] == {"allowed": False, "reason": "metered_network", "meteredConsentAllowed": True}
  n16 = _model(doc, "n16-nav-52205044")
  assert "metered_network" in n16["unselectableReasons"] and n16["request"]["meteredConsentAllowed"] is False
  assert _choose(svc, model_id="n16-nav-52205044", sha=N16, allowMetered=True)[1]["error"]["code"] == "not_selectable"
  assert _choose(svc, allowMetered=False)[1]["error"]["reason"] == "metered_network"
  # another reason too (space): no consent
  rig.free = library.RESERVE_BYTES + len(BLOB) - 1
  doc = svc.document(True)
  assert _model(doc, TEST_ID)["unselectableReasons"] == ["insufficient_space", "metered_network"]
  assert _model(doc, TEST_ID)["request"]["meteredConsentAllowed"] is False
  assert _choose(svc, allowMetered=True)[0] == 507
  rig.free = 100 * GB
  status, body = _choose(svc, allowMetered=True)
  assert status == 202
  # the consented job does not pause on the metered network
  svc.download_once()
  assert svc.document(True)["job"]["phase"] == "pending_apply"


def test_not_enough_space_is_507(rig):
  svc = rig.service()
  _seen_egpu(rig, svc)
  rig.free = library.RESERVE_BYTES + len(BLOB) - 1
  status, body = _choose(svc)
  assert status == 507 and body["error"]["code"] == "insufficient_space"
  assert _model(svc.document(True), TEST_ID)["unselectableReasons"] == ["insufficient_space"]


def test_cancel_and_retry(rig):
  svc = rig.service()
  _seen_egpu(rig, svc)
  status, body = _choose(svc)
  job_id = body["jobId"]
  rig.offroad = False
  svc.download_once()
  status, body = _req(svc, "cancel", jobId=job_id)
  assert status == 200 and body["job"]["phase"] == "cancelled"
  assert not library.partial_path(rig.root, SHA).exists()
  assert _req(svc, "cancel", jobId=job_id)[1]["error"]["code"] == "job_not_cancellable"
  assert _req(svc, "cancel", jobId="nope")[0] == 404
  # a network failure after the automatic retries is retryable; /retry resumes the same job
  rig.offroad = True
  status, body = _choose(svc)
  job_id = body["jobId"]
  rig.catalog.by_sha[SHA]["source"]["url"] = "http://127.0.0.1:9/model"
  for _ in range(4):
    svc._retry_at = 0
    svc.download_once()
  job = svc.document(True)["job"]
  assert job["phase"] == "failed" and job["error"]["code"] == "network" and job["error"]["retryable"] is True
  assert job["retryCount"] == 3
  rig.catalog.by_sha[SHA]["source"]["url"] = rig.url
  status, body = _req(svc, "retry", jobId=job_id)
  assert status == 202 and body["job"]["phase"] == "queued" and body["job"]["retryCount"] == 4
  svc.download_once()
  assert svc.document(True)["job"]["phase"] == "pending_apply"


def test_sha256_mismatch_is_not_retryable_and_a_new_request_starts_again(rig, monkeypatch):
  from openpilot.kovapilot.models import model_download
  real_verify = model_download.verify
  svc = rig.service()
  _seen_egpu(rig, svc)
  status, body = _choose(svc)
  library.partial_path(rig.root, SHA).parent.mkdir(parents=True, exist_ok=True)
  library.partial_path(rig.root, SHA).write_bytes(BLOB[:-1] + b"X")  # a broken part of the full size
  svc.download_once()
  job = svc.document(True)["job"]
  assert job["phase"] == "failed" and job["error"] == {"code": "sha256_mismatch", "retryable": False,
                                                       "message": job["error"]["message"]}
  assert job["resumable"] is False and _model(svc.document(True), TEST_ID)["stored"] == "none"
  assert svc.document(True)["actions"]["retry"] == {"allowed": False, "reason": "not_retryable"}
  status, body = _req(svc, "retry", jobId=body["jobId"])
  assert status == 409 and body["error"]["code"] == "not_retryable"
  monkeypatch.setattr(model_download, "verify", real_verify)
  status, body = _choose(svc)
  assert status == 202
  svc.download_once()
  assert svc.document(True)["job"]["phase"] == "pending_apply"


def test_schedule_false_never_schedules(rig):
  svc = rig.service()
  _seen_egpu(rig, svc)
  status, body = _choose(svc, schedule=False)
  svc.download_once()
  doc = svc.document(True)
  assert doc["job"]["phase"] == "downloaded" and doc["next"] is None and doc["apply"]["state"] == "none"
  # already stored, still schedule false: nothing
  status, body = _choose(svc, schedule=False)
  assert status == 200 and body["jobId"] is None and body["next"] is None and svc.document(True)["next"] is None
  status, body = _choose(svc, schedule=True)
  assert status == 200 and body["jobId"] is None and body["next"]["modelId"] == TEST_ID


def test_download_interrupted_by_a_restart_is_retryable(rig):
  svc = rig.service()
  _seen_egpu(rig, svc)
  _choose(svc)
  with svc.store.locked() as (state, _):
    state["job"]["phase"] = "downloading"
  library.partial_path(rig.root, SHA).parent.mkdir(parents=True, exist_ok=True)
  library.partial_path(rig.root, SHA).write_bytes(BLOB[:1000])
  svc2 = rig.service()
  job = svc2.document(True)["job"]
  assert job["phase"] == "failed" and job["error"]["code"] == "interrupted" and job["error"]["retryable"]
  assert job["resumable"] is True


# --- revision and requestId (API_DRAFT 6-1, 6-2) -----------------------------------------------------------------
def test_revision_moves_only_when_buttons_change(rig, monkeypatch):
  svc = rig.service()
  _seen_egpu(rig, svc)
  r0 = svc.document(True)["revision"]
  assert svc.document(True)["revision"] == r0
  rig.free -= 10 ** 6  # a free space number only
  rig.advance(5000)
  assert svc.document(True)["revision"] == r0
  status, body = _choose(svc)
  r1 = svc.document(True)["revision"]
  assert r1 > r0 and body["revision"] == r1
  with svc.store.locked() as (state, _):
    state["job"]["receivedBytes"] = 12345  # progress only
    state["job"]["progressSeq"] += 1
  assert svc.document(True)["revision"] == r1
  status, body = svc.write("/v1/models/cancel", {"requestId": "stale-1", "jobId": body["jobId"], "expectedRevision": r0}, True)
  assert status == 409 and body["error"]["code"] == "models_changed" and body["error"]["retryable"] is True


def test_request_id_same_answer_first_then_reused_is_refused_and_both_survive_a_restart(rig):
  svc = rig.service()
  _seen_egpu(rig, svc)
  rev = svc.document(True)["revision"]
  body = {"requestId": "req-1", "modelId": TEST_ID, "sha256": SHA, "expectedRevision": rev, "schedule": True}
  first = svc.write("/v1/models/request", body, True)
  assert first[0] == 202
  # the revision moved since, the same request still gets the first answer (checked before the revision)
  assert svc.write("/v1/models/request", dict(body), True) == first
  assert svc.write("/v1/models/request", {**body, "schedule": False}, True)[1]["error"]["code"] == "request_id_reused"
  svc2 = rig.service()
  assert svc2.write("/v1/models/request", dict(body), True) == first
  # a business error is stored too; bad shape and not the owner are not
  stale = {"requestId": "req-2", "jobId": first[1]["jobId"], "expectedRevision": 0}
  answer = svc2.write("/v1/models/cancel", stale, True)
  assert answer[0] == 409 and svc2.write("/v1/models/cancel", stale, True) == answer
  assert svc2.write("/v1/models/cancel", {"requestId": "req-3", "expectedRevision": 0}, True)[0] == 400
  assert svc2.write("/v1/models/cancel", {"requestId": "req-4", "jobId": "x", "expectedRevision": 0}, False)[0] == 403
  requests = json.loads((rig.root / "requests.json").read_text())["entries"]
  assert {e["requestId"] for e in requests} == {"req-1", "req-2"}


def test_wrong_sha256_or_model_is_refused(rig):
  svc = rig.service()
  _seen_egpu(rig, svc)
  assert _choose(svc, sha="0" * 64)[1]["error"]["code"] == "models_changed"
  assert _choose(svc, model_id="nope-00000000")[0] == 404


# --- broken state file ------------------------------------------------------------------------------------------
def test_broken_state_file_is_rebuilt_from_active_json(rig):
  svc = rig.service()
  _applied(rig, svc)
  rev = svc.document(True)["revision"]
  (rig.root / STATE_FILE).write_text("{ broken")
  svc2 = rig.service()
  doc = svc2.document(True)
  assert doc["current"]["modelId"] == TEST_ID  # what modeld loads stays
  assert doc["next"] is None and doc["revision"] != rev
  assert (rig.root / f"{STATE_FILE}.broken").read_text() == "{ broken"


# --- next ignition apply and the verdict -------------------------------------------------------------------------
def test_switch_applies_at_the_next_ignition_and_passes_the_first_drive_check(rig):
  svc = rig.service()
  _downloaded(rig, svc)
  # the car switched on again before 10 s offroad: no swap
  rig.offroad, rig.alive = False, False
  rig.advance(1000)
  svc.tick()
  rig.park(svc, 5)
  assert library.read_active(rig.root) is None
  rig.park(svc, 7)
  assert library.read_active(rig.root) == {"sha256": SHA, "modelId": TEST_ID}
  path, sha = library.selected_big_model(rig.root / "bundled.pkl", rig.root)
  assert path == library.model_path(rig.root, SHA) and sha == SHA
  doc = svc.document(True)
  assert doc["apply"]["verdict"] == "pending" and doc["current"]["modelId"] == "fairy-tale-e62c2ae9"
  rig.ignition(svc)
  doc = svc.document(True)
  assert doc["next"] is None and doc["apply"]["state"] == "loading" and doc["apply"]["verdict"] == "pending_confirm"
  rig.drive(svc, 1)
  doc = svc.document(True)
  assert doc["apply"]["state"] == "trial" and doc["apply"]["loadedSha256"] == SHA
  assert doc["current"]["modelId"] == TEST_ID and doc["current"]["evidence"] == "verified"
  assert doc["current"]["hashLink"] == {"kind": "same_file", "sourceSha256": SHA, "buildRecord": None}
  rig.drive(svc, 300)
  trial = svc.document(True)["apply"]["trial"]
  assert trial["countMode"] == "cumulative" and 290 <= trial["passedSeconds"] <= 301 and trial["ignitions"] == 1
  rig.drive(svc, 305)
  doc = svc.document(True)
  assert doc["apply"]["state"] == "applied" and doc["apply"]["verdict"] == "applied"
  assert doc["previous"]["modelId"] == "fairy-tale-e62c2ae9"


def test_short_drives_add_up_across_ignitions(rig):
  svc = rig.service()
  _downloaded(rig, svc)
  rig.park(svc)
  rig.ignition(svc)
  rig.drive(svc, 300)
  rig.park(svc)
  doc = svc.document(True)
  assert doc["apply"]["verdict"] == "pending_confirm" and doc["apply"]["trial"]["passedSeconds"] >= 290
  rig.ignition(svc)
  rig.drive(svc, 320)
  doc = svc.document(True)
  assert doc["apply"]["verdict"] == "applied" and doc["next"] is None


def test_one_slow_ignition_fails_even_when_the_sum_is_below_1_percent(rig):
  svc = rig.service()
  _downloaded(rig, svc)
  rig.park(svc)
  rig.ignition(svc)
  rig.drive(svc, 400)
  rig.park(svc)
  rig.ignition(svc)
  rig.drive(svc, 60, drop_every=50)  # 2 % this ignition, well under 1 % over both
  doc = svc.document(True)
  assert doc["apply"]["state"] == "failed" and doc["apply"]["failure"]["code"] == "frame_drop"
  assert doc["apply"]["failure"]["thisIgnition"] == "same_model_continues"
  assert doc["apply"]["failure"]["nextIgnition"] == "previous_model"
  assert doc["next"]["kind"] == "revert" and doc["next"]["modelId"] == "fairy-tale-e62c2ae9"
  # this ignition keeps the model (active.json untouched while onroad)
  assert library.read_active(rig.root)["sha256"] == SHA


def test_model_runs_over_50_ms_fail_the_check(rig):
  svc = rig.service()
  _downloaded(rig, svc)
  rig.park(svc)
  rig.ignition(svc)
  rig.drive(svc, 40, slow_every=50)
  doc = svc.document(True)
  assert doc["apply"]["failure"]["code"] == "frame_drop" and doc["apply"]["failure"]["slowFramePerc"] > 1.0


def test_failed_load_runs_the_comma_model_now_and_the_previous_big_model_next(rig):
  svc = rig.service()
  _downloaded(rig, svc)
  rig.park(svc)
  rig.ignition(svc, big_state="failed", failure="load_timeout", running="local")
  rig.drive(svc, 16, big=False)
  doc = svc.document(True)
  assert doc["apply"]["state"] == "failed" and doc["apply"]["verdict"] == "failed"
  assert doc["apply"]["failure"]["code"] == "load_timeout" and doc["apply"]["failure"]["thisIgnition"] == "small_model"
  assert doc["current"]["target"] == "comma" and doc["current"]["fallback"]["reason"] == "load_timeout"
  assert doc["current"]["fallback"]["intendedModelId"] == TEST_ID
  assert doc["next"]["kind"] == "revert" and doc["actions"]["unschedule"] == {"allowed": False, "reason": "revert_not_cancellable"}
  # janpoo 12/02 20:00 1=B: no 'trial_failed' blocker any more, a failure history and a warning instead
  failed = _model(doc, TEST_ID)
  assert "trial_failed" not in failed["unselectableReasons"]
  assert failed["trialHistory"]["failedBefore"] is True and failed["trialHistory"]["failureCount"] == 1
  assert failed["trialHistory"]["failures"][-1]["code"] == "load_timeout"
  assert failed["trialHistory"]["failures"][-1]["thisIgnition"] == "small_model"
  assert failed["warning"]["code"] == "trial_failed_before"
  rig.park(svc)
  assert library.read_active(rig.root) is None  # back to the bundled model
  rig.ignition(svc)
  assert svc.document(True)["apply"]["state"] == "reverting"
  rig.drive(svc, 2)
  doc = svc.document(True)
  assert doc["apply"]["state"] == "reverted" and doc["apply"]["verdict"] == "reverted"
  assert doc["current"]["modelId"] == "fairy-tale-e62c2ae9" and doc["next"] is None


def test_the_one_modeld_retry_is_not_a_failure(rig):
  svc = rig.service()
  _downloaded(rig, svc)
  rig.park(svc)
  rig.ignition(svc, big_state="failed", running="local")
  rig.drive(svc, 3, big=False)
  rig.ignition(svc)  # the onroad cycle of ChestnutRetry, this time it loads
  rig.drive(svc, 2)
  assert svc.document(True)["apply"]["state"] == "trial"


@pytest.mark.parametrize("state,failure,code", [("failed", "sha_mismatch", "sha_mismatch"), ("not_detected", None, "egpu_absent"),
                                                 ("failed", None, "load_failed")])
def test_load_failure_codes(rig, state, failure, code):
  svc = rig.service()
  _downloaded(rig, svc)
  rig.park(svc)
  rig.ignition(svc, big_state=state, failure=failure, running="local")
  rig.drive(svc, 16, big=False)
  assert svc.document(True)["apply"]["failure"]["code"] == code


def test_missing_file_is_file_missing(rig):
  svc = rig.service()
  _downloaded(rig, svc)
  rig.park(svc)
  library.model_path(rig.root, SHA).unlink()
  rig.ignition(svc, big_state="not_built", running="local")
  rig.drive(svc, 16, big=False)
  assert svc.document(True)["apply"]["failure"]["code"] == "file_missing"


def test_other_model_loaded_is_mismatch(rig):
  svc = rig.service()
  _downloaded(rig, svc)
  rig.park(svc)
  rig.ignition(svc, big_sha="9" * 64)
  rig.drive(svc, 1)
  doc = svc.document(True)
  assert doc["apply"]["state"] == "failed" and doc["apply"]["verdict"] == "mismatch"
  assert doc["apply"]["reason"] == "loaded_other_model" and doc["next"]["kind"] == "revert"


def test_modeld_that_read_the_old_selection_waits_for_the_next_ignition(rig):
  svc = rig.service()
  _downloaded(rig, svc)
  rig.park(svc)
  rig.ignition(svc, big_sha=FAIRY, use_active=False)  # started on the old active.json (race at the swap)
  rig.drive(svc, 3)
  doc = svc.document(True)
  assert doc["apply"]["state"] == "pending" and doc["next"]["modelId"] == TEST_ID
  rig.park(svc)
  rig.ignition(svc)
  rig.drive(svc, 2)
  assert svc.document(True)["apply"]["state"] == "trial"


def test_revert_that_fails_too_is_revert_failed_and_nothing_more_happens(rig):
  svc = rig.service()
  _downloaded(rig, svc)
  rig.park(svc)
  rig.ignition(svc)
  rig.drive(svc, 60, drop_every=20)
  assert svc.document(True)["next"]["kind"] == "revert"
  rig.park(svc)
  rig.ignition(svc, big_state="not_detected", running="local")
  rig.drive(svc, 16, big=False)
  doc = svc.document(True)
  assert doc["apply"]["state"] == doc["apply"]["verdict"] == "revert_failed" and doc["next"] is None
  assert doc["current"]["fallback"]["reason"] == "egpu_absent"
  rig.park(svc)
  rig.ignition(svc, big_state="not_detected", running="local")
  rig.drive(svc, 30, big=False)
  assert svc.document(True)["apply"]["state"] == "revert_failed" and svc.document(True)["next"] is None


def test_unschedule_before_and_after_the_offroad_swap(rig):
  svc = rig.service()
  _downloaded(rig, svc)
  status, body = _req(svc, "unschedule")
  assert status == 200 and svc.document(True)["next"] is None and svc.document(True)["apply"]["state"] == "none"
  assert _req(svc, "unschedule")[1]["error"]["code"] == "nothing_scheduled"
  assert _model(svc.document(True), TEST_ID)["stored"] == "verified"  # the file stays
  _choose(svc)
  rig.park(svc)
  assert library.read_active(rig.root)["sha256"] == SHA
  assert svc.document(True)["current"]["modelId"] == "fairy-tale-e62c2ae9"  # not run yet
  status, body = _req(svc, "unschedule")
  assert status == 200 and library.read_active(rig.root) is None
  _choose(svc)
  rig.park(svc)
  rig.ignition(svc)
  rig.drive(svc, 1)
  assert _req(svc, "unschedule")[1]["error"]["code"] == "already_applied"


# --- the applied model stays (janpoo 18:41) ----------------------------------------------------------------------
def test_applied_model_stays_after_ignitions_reboot_gateway_restart_and_reconnect(rig):
  svc = rig.service()
  _applied(rig, svc)
  before = svc.document(True)
  active = (rig.root / "active.json").read_bytes()

  def same(doc):
    assert doc["current"]["modelId"] == TEST_ID and doc["next"] is None
    assert doc["apply"]["verdict"] == "applied" and doc["previous"]["modelId"] == "fairy-tale-e62c2ae9"
    assert (rig.root / "active.json").read_bytes() == active
    assert library.is_verified(rig.root, SHA)

  # many ignitions, long parking
  for _ in range(3):
    rig.ignition(svc)
    rig.drive(svc, 30)
    same(svc.document(True))
    rig.park(svc, 60)
    same(svc.document(True))
  # Gateway restart (a new process on the same files), the app reconnecting = a new GET
  svc = rig.service()
  same(svc.document(True))
  assert svc.document(False)["current"]["modelId"] == TEST_ID
  # device reboot: a new boot id, monotonic from zero, the modeld record cleared
  rig.reboot()
  svc = rig.service()
  same(svc.document(True))
  rig.park(svc, 30)
  rig.ignition(svc)
  rig.drive(svc, 5)
  same(svc.document(True))
  # one ignition without the eGPU: this drive shows the comma model, the choice does not change
  rig.park(svc)
  rig.ignition(svc, big_state="not_detected", running="local")
  rig.drive(svc, 30, big=False)
  doc = svc.document(True)
  assert doc["current"]["fallback"]["reason"] == "egpu_absent" and doc["next"] is None
  assert doc["apply"]["verdict"] == "applied" and (rig.root / "active.json").read_bytes() == active
  rig.park(svc)
  rig.ignition(svc)
  rig.drive(svc, 2)
  same(svc.document(True))
  assert svc.document(True)["revision"] >= before["revision"]


def test_nothing_is_scheduled_without_a_new_request(rig):
  svc = rig.service()
  _applied(rig, svc)
  for restart in range(3):
    svc = rig.service()
    if restart == 1:
      rig.reboot()
    for _ in range(20):
      rig.advance(30_000)
      svc.tick()
    assert svc.document(True)["next"] is None
    state = json.loads((rig.root / STATE_FILE).read_text())
    assert state["next"] is None and state["active"]["sha256"] == SHA


def test_choosing_the_bundled_model_again_is_a_new_request(rig):
  svc = rig.service()
  _applied(rig, svc)
  status, body = _choose(svc, model_id="fairy-tale-e62c2ae9", sha=FAIRY)
  assert status == 200 and body["next"]["modelId"] == "fairy-tale-e62c2ae9" and body["jobId"] is None
  rig.park(svc)
  assert library.read_active(rig.root) is None
  rig.ignition(svc)
  rig.drive(svc, 610)
  doc = svc.document(True)
  assert doc["apply"]["verdict"] == "applied" and doc["current"]["modelId"] == "fairy-tale-e62c2ae9"
  assert doc["previous"]["modelId"] == TEST_ID


def test_at_most_three_models_are_kept(rig):
  svc = rig.service()
  _applied(rig, svc)
  for n in range(3):
    sha = hashlib.sha256(f"old {n}".encode()).hexdigest()
    library.model_dir(rig.root, sha).mkdir(parents=True)
    library.model_path(rig.root, sha).write_bytes(b"x")
  rig.park(svc)
  assert library.stored_models(rig.root) == [SHA]


# --- kova_modelsel_fix_1202 (janpoo6427 2026-12-02 20:00 1=B, 2=A; checker 19:58) ------------------------------
# 1=B: a model that failed its first-drive check here can be chosen again; the app gets the history and a warning,
#      the new choice is checked again from the start with the same limits, failing again goes back again, and
#      nothing schedules or tries it again by itself.
# 2=A: before the eGPU ran once on the new code (egpuSeen) no eGPU model can be chosen, and the reason is in the list.
# checker 19:58: a reader who is not the owner gets nothing offered per model either (the POST was already 403).
def _fail_once_and_revert(rig, svc):
  """Choose the test model, fail its first-drive check with 2 % dropped frames, and drive the revert."""
  rig.park(svc)
  rig.ignition(svc)
  rig.drive(svc, 60, drop_every=50)
  doc = svc.document(True)
  assert doc["apply"]["state"] == "failed" and doc["apply"]["failure"]["code"] == "frame_drop"
  assert doc["next"]["kind"] == "revert" and doc["next"]["modelId"] == "fairy-tale-e62c2ae9"
  rig.park(svc)
  rig.ignition(svc)
  rig.drive(svc, 2)
  doc = svc.document(True)
  assert doc["apply"]["state"] == "reverted" and doc["current"]["modelId"] == "fairy-tale-e62c2ae9"
  return doc


def _nothing_happens_by_itself(rig, svc, active_sha):
  """Ignitions, parking, a Gateway restart and a reboot: no plan appears, active.json stays."""
  before = (rig.root / "active.json").read_bytes() if (rig.root / "active.json").exists() else None
  for _ in range(3):
    rig.park(svc, 30)
    rig.ignition(svc)
    rig.drive(svc, 30)
    doc = svc.document(True)
    assert doc["next"] is None
    assert doc["job"] is None or doc["job"]["phase"] not in ("queued", "downloading", "paused", "verifying")
  svc = rig.service()
  rig.reboot()
  svc = rig.service()
  for _ in range(20):
    rig.advance(30_000)
    svc.tick()
  rig.park(svc, 30)
  rig.ignition(svc)
  rig.drive(svc, 5)
  doc = svc.document(True)
  assert doc["next"] is None
  assert doc["apply"]["state"] not in ("pending", "loading", "trial")
  after = (rig.root / "active.json").read_bytes() if (rig.root / "active.json").exists() else None
  assert after == before
  assert (library.read_active(rig.root) or {}).get("sha256") == active_sha
  state = json.loads((rig.root / STATE_FILE).read_text())
  assert state["next"] is None
  return svc


def test_failed_model_can_be_chosen_again_and_is_checked_again_from_the_start(rig):
  svc = rig.service()
  _downloaded(rig, svc)
  rig.park(svc)
  rig.ignition(svc)
  rig.drive(svc, 60, drop_every=50)
  doc = svc.document(True)
  assert doc["apply"]["state"] == "failed" and doc["apply"]["failure"]["code"] == "frame_drop"
  model = _model(doc, TEST_ID)
  history = model["trialHistory"]
  assert history["failedBefore"] is True and history["failureCount"] == 1 and len(history["failures"]) == 1
  first = history["failures"][0]
  # when, why, how many percent
  assert first["at"]["unixMs"] is not None and first["at"]["bootId"] == rig.boot
  assert first["code"] == "frame_drop" and first["detail"] and first["thisIgnition"] == "same_model_continues"
  assert first["frameDropPerc"] > 1.0 and first["slowFramePerc"] == 0.0
  assert 30.0 <= first["maxExecutionMs"] <= 40.0 and first["passedSeconds"] >= 25
  assert model["warning"] == {"code": "trial_failed_before", "message": model["warning"]["message"]}
  assert "다시" in model["warning"]["message"]
  # while this drive still runs it and the revert waits, it is the current model: not offered now
  assert model["unselectableReasons"] == ["already_current"] and model["request"]["allowed"] is False
  status, body = _choose(svc)
  assert status == 409 and body["error"]["reason"] == "already_current"
  doc = svc.document(True)
  assert doc["next"]["kind"] == "revert" and doc["next"]["modelId"] == "fairy-tale-e62c2ae9"

  # the revert runs; after it the failed model is offered again, with its warning
  rig.park(svc)
  rig.ignition(svc)
  rig.drive(svc, 2)
  doc = svc.document(True)
  assert doc["apply"]["state"] == "reverted" and doc["current"]["modelId"] == "fairy-tale-e62c2ae9"
  model = _model(doc, TEST_ID)
  assert model["selectable"] is True and model["unselectableReasons"] == []
  assert model["request"] == {"allowed": True, "reason": None, "meteredConsentAllowed": False}
  assert model["warning"]["code"] == "trial_failed_before" and model["trialHistory"]["failureCount"] == 1

  # not chosen: nothing tries it again by itself
  svc = _nothing_happens_by_itself(rig, svc, None)
  assert _model(svc.document(True), TEST_ID)["trialHistory"]["failureCount"] == 1

  # chosen again: a new plan, checked from the start with the same limits
  status, body = _choose(svc)
  assert status == 200 and body["jobId"] is None and body["next"]["modelId"] == TEST_ID and body["next"]["kind"] == "switch"
  doc = svc.document(True)
  assert doc["apply"]["state"] == "pending" and doc["apply"]["expectedSourceSha256"] == SHA
  assert doc["apply"]["failure"] is None and doc["apply"]["trial"] is None
  rig.park(svc)
  rig.ignition(svc)
  rig.drive(svc, 1)
  trial = svc.document(True)["apply"]["trial"]
  assert svc.document(True)["apply"]["state"] == "trial"
  assert trial["requiredSeconds"] == 600 and trial["ignitions"] == 1 and trial["passedSeconds"] <= 1
  assert trial["frameDropPerc"] == 0.0 and trial["slowFramePerc"] == 0.0

  # failing again goes back to the previous model again, and the history has both
  rig.drive(svc, 60, drop_every=50)
  doc = svc.document(True)
  assert doc["apply"]["state"] == "failed" and doc["apply"]["failure"]["code"] == "frame_drop"
  assert doc["next"]["kind"] == "revert" and doc["next"]["modelId"] == "fairy-tale-e62c2ae9"
  history = _model(doc, TEST_ID)["trialHistory"]
  assert history["failureCount"] == 2 and [f["code"] for f in history["failures"]] == ["frame_drop", "frame_drop"]
  rig.park(svc)
  assert library.read_active(rig.root) is None
  rig.ignition(svc)
  rig.drive(svc, 2)
  assert svc.document(True)["apply"]["state"] == "reverted"
  svc = _nothing_happens_by_itself(rig, svc, None)
  state = json.loads((rig.root / STATE_FILE).read_text())
  assert state["trialFailed"] == [SHA] and state["trialHistory"][SHA]["count"] == 2


def test_failed_model_chosen_again_can_pass_and_keeps_its_history(rig):
  svc = rig.service()
  _downloaded(rig, svc)
  _fail_once_and_revert(rig, svc)
  assert _choose(svc)[0] == 200
  rig.park(svc)
  rig.ignition(svc)
  rig.drive(svc, 300)
  # not passed before the full 10 minutes of this new check (the earlier 60 s do not count)
  assert svc.document(True)["apply"]["state"] == "trial"
  rig.drive(svc, 310)
  doc = svc.document(True)
  assert doc["apply"]["verdict"] == "applied" and doc["current"]["modelId"] == TEST_ID and doc["next"] is None
  assert doc["previous"]["modelId"] == "fairy-tale-e62c2ae9"
  assert _model(doc, TEST_ID)["trialHistory"]["failureCount"] == 1
  _nothing_happens_by_itself(rig, svc, SHA)


def test_failed_load_chosen_again_fails_the_same_way_and_goes_back_again(rig):
  svc = rig.service()
  _downloaded(rig, svc)
  for n in (1, 2):
    rig.park(svc)
    rig.ignition(svc, big_state="failed", failure="load_failed", running="local")
    rig.drive(svc, 16, big=False)
    doc = svc.document(True)
    assert doc["apply"]["state"] == "failed" and doc["apply"]["failure"]["code"] == "load_failed"
    assert doc["next"]["kind"] == "revert"
    history = _model(doc, TEST_ID)["trialHistory"]
    assert history["failureCount"] == n and history["failures"][-1]["frameDropPerc"] is None
    rig.park(svc)
    rig.ignition(svc)
    rig.drive(svc, 2)
    assert svc.document(True)["apply"]["state"] == "reverted"
    if n == 1:
      assert _choose(svc)[0] == 200
  _nothing_happens_by_itself(rig, svc, None)


def test_failure_history_keeps_the_last_five(rig):
  svc = rig.service()
  _downloaded(rig, svc)
  for n in range(7):
    if n:
      assert _choose(svc)[0] == 200
    rig.park(svc)
    rig.ignition(svc, big_state="failed", failure="load_timeout", running="local")
    rig.drive(svc, 16, big=False)
    rig.park(svc)
    rig.ignition(svc)
    rig.drive(svc, 2)
  history = _model(svc.document(True), TEST_ID)["trialHistory"]
  assert history["failureCount"] == 7 and len(history["failures"]) == 5


def test_state_file_without_the_history_still_shows_the_failure(rig):
  # a state.json written by fd4615f7d: trialFailed only
  svc = rig.service()
  _seen_egpu(rig, svc)
  state = json.loads((rig.root / STATE_FILE).read_text())
  state.pop("trialHistory")
  state["trialFailed"] = [SHA]
  (rig.root / STATE_FILE).write_text(json.dumps(state))
  svc = rig.service()
  model = _model(svc.document(True), TEST_ID)
  assert model["trialHistory"] == {"failedBefore": True, "failureCount": 1, "failures": []}
  assert model["warning"]["code"] == "trial_failed_before" and model["selectable"] is True
  assert not (rig.root / f"{STATE_FILE}.broken").exists()


def test_never_failed_model_has_no_warning(rig):
  svc = rig.service()
  _seen_egpu(rig, svc)
  model = _model(svc.document(True), TEST_ID)
  assert model["trialHistory"] == {"failedBefore": False, "failureCount": 0, "failures": []}
  assert model["warning"] is None


def test_egpu_not_seen_blocks_every_egpu_model_with_its_reason_first(rig):
  # 2=A: kept as it was; the reason is the first one for the official model, also on a metered network
  svc = rig.service()
  rig.device["networkMetered"] = True
  doc = svc.document(True)
  assert doc["hardware"]["egpuSeen"] is False
  for model in doc["models"]:
    assert model["selectable"] is False and "egpu_not_seen" in model["unselectableReasons"]
  test = _model(doc, TEST_ID)
  assert test["unselectableReasons"] == ["egpu_not_seen", "metered_network"]
  assert test["request"] == {"allowed": False, "reason": "egpu_not_seen", "meteredConsentAllowed": False}
  status, body = _choose(svc, allowMetered=True)
  assert status == 409 and body["error"]["reason"] == "egpu_not_seen"
  # the comma model on its own (no eGPU) does not unlock it
  rig.ignition(svc, big_state="not_detected", running="local")
  rig.drive(svc, 5, big=False)
  rig.park(svc)
  assert svc.document(True)["hardware"]["egpuSeen"] is False
  assert _model(svc.document(True), TEST_ID)["request"]["reason"] == "egpu_not_seen"


def test_reader_who_is_not_the_owner_is_offered_nothing_per_model(rig):
  # checker 12/02 19:58: actions were off but models[].request.allowed could be true
  svc = rig.service()
  _seen_egpu(rig, svc)
  owner, reader = svc.document(True), svc.document(False)
  assert owner["revision"] == reader["revision"]
  assert _model(owner, TEST_ID)["request"] == {"allowed": True, "reason": None, "meteredConsentAllowed": False}
  for model in reader["models"]:
    assert model["selectable"] is False and model["unselectableReasons"][0] == "not_authorized"
    assert model["request"]["allowed"] is False and model["request"]["reason"] == "not_authorized"
    assert model["request"]["meteredConsentAllowed"] is False
  assert _model(reader, TEST_ID)["unselectableReasons"] == ["not_authorized"]
  assert all(action == {"allowed": False, "reason": "not_authorized"} for action in reader["actions"].values())
  # the other reasons still show after it
  assert _model(reader, "fairy-tale-e62c2ae9")["unselectableReasons"] == ["not_authorized", "already_current"]
  # metered: consent offered to the owner only
  rig.device["networkMetered"] = True
  owner, reader = svc.document(True), svc.document(False)
  assert owner["revision"] == reader["revision"]
  assert _model(owner, TEST_ID)["request"]["meteredConsentAllowed"] is True
  assert _model(reader, TEST_ID)["request"] == {"allowed": False, "reason": "not_authorized", "meteredConsentAllowed": False}
  assert _model(reader, TEST_ID)["unselectableReasons"] == ["not_authorized", "metered_network"]
  # reading as a reader does not move the revision
  rev = owner["revision"]
  for _ in range(3):
    svc.document(False)
  assert svc.document(True)["revision"] == rev
  status, body = svc.write("/v1/models/request", {"requestId": "r-1", "modelId": TEST_ID, "sha256": SHA, "schedule": True,
                                                  "allowMetered": True, "expectedRevision": rev}, False)
  assert status == 403 and body["error"]["code"] == "not_authorized" and svc.document(True)["job"] is None
